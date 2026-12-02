"""Where the channel numbers come from - and the seam an external simulator plugs into.

`radio_net` never computes a link itself: it asks a backend for the instantaneous quality
of one link and keeps the bookkeeping (smoothing, up/down hysteresis, per-frame draws,
delivery, logging) to itself. That split is deliberate. The organisers allow an external
communication simulator such as ns-3 as an extra layer (Q26) and say they will vary
communication parameters themselves during evaluation (Q25, Q27), so the channel has to be
replaceable without touching the swarm.

    InternalBackend   the model this stack is validated against: log-distance path loss,
                      logistic PDR in SNR, obstacle and canopy attenuation from the map,
                      Rayleigh-ish fading, and the organisers' 100 m hard range. Shares its
                      equations and its numbers with the Stage 1 Python simulator, so a
                      result here and a result there rest on one set of assumptions.

    Ns3Backend        ns-3 answers each link query through the uavx-bridge ns-3 program
                      (802.11a PHY error model, log-distance + hard R_COMM range). Fails at
                      start-up with a clear message if the bridge is not running, rather
                      than silently falling back to the internal model.

Select one from a scenario:

    radio_backend: internal          # the default
    radio_backend: ns3               # needs a running ns-3 uavx-bridge (UAVX_NS3_ENDPOINT, default 127.0.0.1:5577)

A backend sees node ids and ground-truth positions, which is all an external simulator
needs to build its own topology every update interval.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

from .radio_model import RadioParams, latency_ms, mean_snr_db, pdr_from_snr


@dataclass
class LinkQuality:
    """One link as the channel sees it, before radio_net's smoothing and hysteresis."""
    pdr: float                 # instantaneous delivery ratio of the channel itself
    snr_db: float
    latency_ms: float
    distance_m: float
    extra_loss_db: float = 0.0
    label: str = ""            # why it is degraded: "obstructed", "canopy", "jamming", ...


class ChannelBackend:
    name = "abstract"

    def __init__(self, params: RadioParams, world_map=None, rng=None):
        self.p = params
        self.map = world_map
        self.rng = rng

    def evaluate(self, a: str, b: str, pos_a, pos_b, gcs_link: bool,
                 extra_loss_db: float = 0.0, t: float = 0.0) -> LinkQuality:
        raise NotImplementedError

    def info(self) -> dict:
        return {"backend": self.name, "max_range_m": self.p.max_range_m,
                "frame_bits": self.p.frame_bits}


class InternalBackend(ChannelBackend):
    """The stack's own channel model (see radio_model.py)."""

    name = "internal"

    def evaluate(self, a: str, b: str, pos_a, pos_b, gcs_link: bool,
                 extra_loss_db: float = 0.0, t: float = 0.0) -> LinkQuality:
        label = ""
        extra = float(extra_loss_db)
        if self.map is not None:
            blocked = self.map.los_loss_db(pos_a, pos_b)
            if blocked > 0.0:
                extra += blocked
                label = "obstructed"
        snr, d = mean_snr_db(self.p, pos_a, pos_b, gcs_link, extra)
        if self.p.fading_sigma_db > 0 and self.rng is not None:
            snr += self.rng.gauss(0.0, self.p.fading_sigma_db)
        pdr = 0.0 if d > self.p.max_range_m else pdr_from_snr(self.p, snr)
        return LinkQuality(pdr=pdr, snr_db=snr, latency_ms=latency_ms(self.p, max(pdr, 0.05)),
                           distance_m=d, extra_loss_db=extra, label=label)


class Ns3Backend(ChannelBackend):
    """ns-3 as the channel: a running `uavx-bridge` ns-3 program answers every link query.

    Every `update_interval_s` radio_net asks for each link with Gazebo ground-truth positions.
    This class forwards the question over a local TCP socket to the ns-3 bridge
    (ns-3.44 scratch/uavx-bridge), which computes it with ns-3's own models:

      path loss      LogDistancePropagationLossModel with radio.yaml's exponent and reference
                     loss, on the same R_COMM-scaled distance as the internal model
      hard range     no link at all beyond max_range_m (R_COMM, Q13)
      frame success  NistErrorRateModel, 802.11a OFDM 6 Mbit/s, over frame_bits
      delay          the frame's 802.11a airtime times the expected number of tries

    The map's obstacle and canopy attenuation is computed here (the same WorldMap the internal
    backend uses) and passed to ns-3 as extra loss, so trees and buildings still shadow links.
    radio_net keeps the smoothing, hysteresis, per-frame draw, impairments and logging.

    Start the bridge first, then select it in a scenario (`radio_backend: ns3`). The endpoint is
    UAVX_NS3_ENDPOINT (default 127.0.0.1:5577). If the bridge is not running this fails at start-up
    instead of falling back, so a run never reports numbers from a channel it did not use.
    """

    name = "ns3"

    def __init__(self, params: RadioParams, world_map=None, rng=None, endpoint: str | None = None):
        super().__init__(params, world_map, rng)
        import socket
        self.endpoint = endpoint or os.environ.get("UAVX_NS3_ENDPOINT", "") or "127.0.0.1:5577"
        host, _, port = self.endpoint.rpartition(":")
        try:
            self.sock = socket.create_connection((host or "127.0.0.1", int(port)), timeout=5.0)
        except OSError as e:
            raise RuntimeError(
                f"radio_backend 'ns3': no ns-3 bridge at {self.endpoint} ({e}). Start it first: "
                "./ns3 run \"uavx-bridge --port=5577\" in the ns-3.44 folder, or use radio_backend: internal.") from e
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.fh = self.sock.makefile("rw", encoding="ascii", newline="\n")
        p = params
        self._ask(f"P {p.tx_power_dbm} {p.uav_antenna_gain_dbi} {p.gcs_antenna_gain_dbi} {p.path_loss_ref_db} "
                  f"{p.path_loss_exponent} {p.noise_floor_dbm} {p.max_range_m} {p.reference_range_m} {p.frame_bits}")
        self.queries = 0

    def _ask(self, line: str) -> str:
        self.fh.write(line + "\n")
        self.fh.flush()
        reply = self.fh.readline().strip()
        if not reply or reply == "ERR":
            raise RuntimeError(f"ns-3 bridge at {self.endpoint} did not answer {line.split()[0]!r}")
        return reply

    def evaluate(self, a: str, b: str, pos_a, pos_b, gcs_link: bool,
                 extra_loss_db: float = 0.0, t: float = 0.0,
                 survive: float = 1.0, impairment: str = "") -> LinkQuality:
        label = ""
        extra = float(extra_loss_db)
        if self.map is not None:
            blocked = self.map.los_loss_db(pos_a, pos_b)
            if blocked > 0.0:
                extra += blocked
                label = "obstructed"
        ax, ay, az = (float(v) for v in tuple(pos_a)[:3])
        bx, by, bz = (float(v) for v in tuple(pos_b)[:3])
        # survive / impairment only tell ns-3 what the console disturbances do to this link (for its
        # live view, logs and replay); the reply is the channel alone, as from the internal backend.
        tag = (impairment or label or "-").replace(" ", "_")
        reply = self._ask(f"E {t:.3f} {a} {ax:.2f} {ay:.2f} {az:.2f} {b} {bx:.2f} {by:.2f} {bz:.2f} "
                          f"{int(bool(gcs_link))} {extra:.3f} {float(survive):.4f} {tag}")
        pdr, snr, lat, dist = (float(v) for v in reply.split())
        self.queries += 1
        return LinkQuality(pdr=pdr, snr_db=snr, latency_ms=lat, distance_m=dist, extra_loss_db=extra, label=label)

    def disturbances(self, t: float, state: dict) -> None:
        """Tell ns-3 which disturbances are in force (outages, failed UAVs, packet loss, BER, jamming)."""
        import json
        self._ask(f"D {t:.3f} " + json.dumps(state, separators=(",", ":")))

    def info(self) -> dict:
        out = super().info()
        out.update({"endpoint": self.endpoint, "queries": self.queries,
                    "models": "ns-3 LogDistance + Range, NistErrorRateModel 802.11a 6 Mbit/s"})
        return out


BACKENDS = {"internal": InternalBackend, "ns3": Ns3Backend}


def make_backend(name: str, params: RadioParams, world_map=None, rng=None) -> ChannelBackend:
    key = (name or "internal").strip().lower()
    if key not in BACKENDS:
        raise ValueError(f"unknown radio_backend {name!r}; available: {sorted(BACKENDS)}")
    return BACKENDS[key](params, world_map, rng)


def hops_to_pdr(link_pdrs) -> float:
    """End-to-end delivery ratio of a multi-hop route: the product of its hops."""
    out = 1.0
    for pdr in link_pdrs:
        out *= max(0.0, min(1.0, pdr))
    return out


def etx_of_route(link_pdrs) -> float:
    """Expected transmissions for one frame over a route (infinite if a hop is dead)."""
    total = 0.0
    for pdr in link_pdrs:
        if pdr <= 0.0:
            return math.inf
        total += 1.0 / pdr
    return total
