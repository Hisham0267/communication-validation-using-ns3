/*
 * UAV-X Stage 2 (Team Sampati, UAVX_PROJECT_S2) — the team's OWN communication stack in ns-3
 *
 * This is a line-by-line port of the repository's radio layer, run over a packet-level
 * IEEE 802.11 ad hoc radio instead of the repo's emulated radio_net:
 *
 *   routing.py         ETX distance-vector to the GCS (RouteTable): neighbour PDR from
 *                      broadcast sequence gaps over a 5 s window, ETX = 1/PDR, weak-link
 *                      penalty, 15 % hysteresis, 3 s staleness, loop check, max_hops 14.
 *   radio_endpoint.py  frames with src / dst / final_dst / seq / msg_id / stamp / attempt /
 *                      hops / ttl / route; ARQ (retry 1 s, x1.5, cap 4 s, tick 0.2 s),
 *                      outbox flush on route-up and link-restored, hop-by-hop forwarding by
 *                      each node's own table, reverse-path learning for ACKs/replies (20 s),
 *                      duplicate suppression.
 *   companion.py       1 Hz STATUS broadcast carrying the route advert, plus a unicast STATUS
 *                      to the GCS every 2nd tick when multi-hop; route tick 0.5 s; next-hop
 *                      rule (direct neighbour > route to GCS > reverse path); POI_REPORT
 *                      (reliable); TASK_DONE (reliable).
 *   gcs.py             1 Hz HEARTBEAT (cost 0); POI_CONFIRMED and TASKS (reliable).
 *   radio.yaml         channel: Ptx 12.6 dBm, log-distance PL0 40 dB, n = 2.6, noise floor
 *                      -90 dBm, hard 100 m range. radio_net's 2 Hz link up/down view
 *                      (observe_links) is reproduced with --linkOracle=1 (default).
 *
 * Mobility, either:
 *   built-in gc1 plan (default): GCS mast at (-615, 0, 10) m (organisers, 30 Nov 2026), 14 UAVs from the apron,
 *     relay_plan.py anchors (first hop 77.9 m, then 90 m) at 60 m, one surveyor at 35 m,
 *     T10 at (485, 485) first and 9 seeded PoIs appearing in [30, 1800] s, survey 20 s each,
 *     chain re-anchoring by straight-line interpolation (keeps every hop <= 90 m),
 *     relay failure re-plan after the GCS fail timeout (8 s), return and land at 1500 s;
 *   or trace replay (--positions=FILE [--events=FILE]) from a real Gazebo run, converted
 *     with convert_run.py from the referee's timeseries.csv and events.jsonl.
 *
 * Every frame is a real 802.11 frame: unicast hops get the MAC ACK and retries, broadcasts
 * (STATUS / HEARTBEAT) do not, and hidden terminals along the chain collide.
 */

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/netanim-module.h"
#include "ns3/network-module.h"
#include "ns3/wifi-module.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <sys/stat.h>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("UavxStack");

static const double INF = std::numeric_limits<double>::infinity();
static std::string F(double v, int p = 3);
static const int BCAST = 255;
static const int GCS = 0;

// --------------------------------------------------------------------------------------
// Configuration (defaults = gc1.yaml / radio.yaml / code defaults of the repository)
// --------------------------------------------------------------------------------------
struct StackConfig
{
    uint32_t nUav = 14;
    double simTime = 2700;      // s: gc1.yaml duration_s (45 min)
    double missionTime = 2600;  // gcs_logic.mission_time_s (gc1.yaml, Dec 2026)
    double poiWindow = 1800;    // targets.appear_window_s upper end: last PoI at 30 min
    uint32_t seed = 1;
    // radio.yaml
    double txPowerDbm = 12.6;
    double pl0 = 40.0;
    double plExp = 2.6;
    double noiseFloorDbm = -90.0;
    double maxRange = 100.0; // R_COMM
    double gcsX = -615.0, gcsY = 0.0; // GCS mast (organisers' update, 30 Nov 2026)
    std::string dataMode = "OfdmRate6Mbps";
    bool linkOracle = true; // radio_net /radio/network_state -> RouteTable.observe_links
    double ber = 0;
    // routing (gc1.yaml routing: + RouteParams defaults)
    double windowS = 5.0;
    double staleS = 3.0;
    double hysteresis = 0.15;
    double minLinkPdr = 0.7;
    double weakPenalty = 10.0;
    double minUsablePdr = 0.15;
    int maxHops = 14;
    // endpoint
    double retryS = 1.0;
    double maxRetryS = 4.0;
    double reverseTtlS = 20.0;
    // companion / gcs
    double statusPeriod = 1.0;
    double heartbeatS = 1.0;
    double lostLinkS = 4.0;
    // frame sizes (JSON bodies of the repo's messages, bytes)
    uint32_t szStatus = 560;
    uint32_t szHeartbeat = 80;
    uint32_t szReport = 260;
    uint32_t szAck = 40;
    uint32_t szTasks = 320;
    uint32_t szConfirmed = 110;
    uint32_t szTaskDone = 130;
    // built-in gc1 plan
    double speed = 10.0;
    double climbRate = 3.0;
    double relayAlt = 60.0;
    double surveyAlt = 35.0;
    double surveyS = 20.0;
    double detectDelay = 2.0;  // arrival -> camera detection
    double failTimeout = 8.0;  // gcs_logic.fail_timeout_s
    uint32_t nTargets = 9;
    uint32_t atStart = 2;
    // disturbances
    int killUav = -1;
    double killTime = -1;
    int killBeforePoi = -1;
    std::string plan = "chain"; // chain: 1 surveyor + full relay chain | assign: surveyors to PoIs first, then 1 relay per PoI
    uint32_t nSurveyors = 7;
    std::string metric = "etx"; // etx (the team's router) | hop (min-hop, what AODV/OLSR/DSDV use)
    double reportEvery = 10.0;  // monitor plan: one POI_REPORT every this many seconds
    // interference zone: every frame received inside it gets jamBer bit errors while active
    double jamX = 0, jamY = 0, jamR = 0, jamStart = -1, jamEnd = -1, jamBer = 3e-4;
    double berStart = -1, berEnd = -1; // --ber only inside this window (default: always)
    bool animPackets = true;
    std::string assign = "repo"; // relay assignment: repo (relay_plan.py as coded) | fixed // kill the middle relay of this PoI's chain 1 s before its detection
    int outageUav = -1;
    double outageStart = -1;
    double outageDur = 0;
    // trace replay
    std::string positions = "";
    std::string events = "";
    std::string pois = ""; // trace replay: poi,name,x,y,appear (true PoI positions from the Gazebo run)
    // output
    std::string outDir = "uavx-stack-results";
    std::string tag = "";
    bool anim = false;
    bool viz = false;
};

static StackConfig g;
static Vector
GcsPos()
{
    return Vector(g.gcsX, g.gcsY, 10);
}
static std::ofstream* gViz = nullptr; // --viz=1: event log for the playback viewer

// --------------------------------------------------------------------------------------
// Frame (RadioPacket.msg)
// --------------------------------------------------------------------------------------
enum Kind : uint8_t
{
    HEARTBEAT = 1,
    STATUS,
    POI_REPORT,
    ACK,
    TASKS,
    POI_CONFIRMED,
    TASK_DONE
};

static const char*
KindName(int k)
{
    static const char* n[] = {"?", "HEARTBEAT", "STATUS", "POI_REPORT", "ACK", "TASKS", "POI_CONFIRMED", "TASK_DONE"};
    return (k >= 1 && k <= 7) ? n[k] : "?";
}

struct Frame
{
    uint8_t kind = 0;
    uint8_t src = 0;
    uint8_t dst = 0;      // link-level next hop or BCAST
    uint8_t finalDst = 0; // end-to-end destination or BCAST
    uint32_t seq = 0;
    uint32_t msgId = 0;   // 0 = best effort
    double stamp = 0;     // creation time at the ORIGINAL sender
    uint8_t attempt = 1;
    uint8_t hops = 0;
    uint8_t ttl = 14;
    std::vector<uint8_t> route;
    // body fields used by the stack
    double advCost = INF;
    int16_t advNextHop = -1;
    uint8_t advHops = 0;
    uint32_t ackFor = 0;
    int16_t poi = -1;
    uint32_t bodySize = 0;
};

static Ptr<Packet>
Encode(const Frame& f)
{
    std::vector<uint8_t> b;
    auto put = [&](const void* p, size_t n) {
        const uint8_t* c = (const uint8_t*)p;
        b.insert(b.end(), c, c + n);
    };
    put(&f.kind, 1);
    put(&f.src, 1);
    put(&f.dst, 1);
    put(&f.finalDst, 1);
    put(&f.seq, 4);
    put(&f.msgId, 4);
    put(&f.stamp, 8);
    put(&f.attempt, 1);
    put(&f.hops, 1);
    put(&f.ttl, 1);
    uint8_t rl = f.route.size();
    put(&rl, 1);
    put(f.route.data(), rl);
    put(&f.advCost, 8);
    put(&f.advNextHop, 2);
    put(&f.advHops, 1);
    put(&f.ackFor, 4);
    put(&f.poi, 2);
    put(&f.bodySize, 4);
    // the frame header is ~40 B + route; the JSON body is padded to its real size
    if (b.size() < f.bodySize + 40)
    {
        b.resize(f.bodySize + 40, 0);
    }
    return Create<Packet>(b.data(), b.size());
}

static bool
Decode(Ptr<Packet> p, Frame& f)
{
    std::vector<uint8_t> b(p->GetSize());
    p->CopyData(b.data(), b.size());
    size_t o = 0;
    auto get = [&](void* d, size_t n) {
        if (o + n > b.size())
        {
            return false;
        }
        std::memcpy(d, b.data() + o, n);
        o += n;
        return true;
    };
    uint8_t rl = 0;
    if (!get(&f.kind, 1) || !get(&f.src, 1) || !get(&f.dst, 1) || !get(&f.finalDst, 1) || !get(&f.seq, 4) ||
        !get(&f.msgId, 4) || !get(&f.stamp, 8) || !get(&f.attempt, 1) || !get(&f.hops, 1) || !get(&f.ttl, 1) ||
        !get(&rl, 1))
    {
        return false;
    }
    f.route.resize(rl);
    if (!get(f.route.data(), rl) || !get(&f.advCost, 8) || !get(&f.advNextHop, 2) || !get(&f.advHops, 1) ||
        !get(&f.ackFor, 4) || !get(&f.poi, 2) || !get(&f.bodySize, 4))
    {
        return false;
    }
    return true;
}

// --------------------------------------------------------------------------------------
// routing.py — RouteTable
// --------------------------------------------------------------------------------------
struct Neighbour
{
    int id;
    double pdr = 0;
    double cost = INF;
    int nextHop = -1;
    int hops = 0;
    double lastT = -INF;
    double lastAdT = -INF;
    std::deque<std::pair<double, uint32_t>> seen;

    bool Fresh(double t, double stale) const
    {
        return (t - lastT) <= stale && (t - lastAdT) <= stale;
    }
};

class RouteTable
{
  public:
    int id;
    std::map<int, Neighbour> nb;
    int nextHop = -1;
    double cost = INF;
    int hops = 0;
    uint32_t changes = 0;
    std::optional<std::set<int>> localLinks;

    double LinkCost(double pdr) const
    {
        if (g.metric == "hop")
        {
            return 1.0;
        }
        double c = 1.0 / std::max(pdr, 1e-3);
        return pdr < g.minLinkPdr ? c + g.weakPenalty : c;
    }

    Neighbour& Get(int src)
    {
        auto it = nb.find(src);
        if (it == nb.end())
        {
            Neighbour n;
            n.id = src;
            it = nb.emplace(src, n).first;
        }
        return it->second;
    }

    void OnFrame(int src, uint32_t seq, double t)
    {
        if (src == id)
        {
            return;
        }
        Neighbour& n = Get(src);
        n.seen.emplace_back(t, seq);
        while (!n.seen.empty() && t - n.seen.front().first > g.windowS)
        {
            n.seen.pop_front();
        }
        n.lastT = t;
        if (n.seen.size() < 2)
        {
            n.pdr = n.seen.empty() ? 0.0 : 0.5;
        }
        else
        {
            uint32_t lo = UINT32_MAX, hi = 0;
            for (auto& s : n.seen)
            {
                lo = std::min(lo, s.second);
                hi = std::max(hi, s.second);
            }
            double expected = double(hi - lo + 1);
            n.pdr = std::min(1.0, n.seen.size() / std::max(expected, 1.0));
        }
    }

    void OnAdvert(int src, double c, int nh, int h, double t)
    {
        if (src == id)
        {
            return;
        }
        Neighbour& n = Get(src);
        n.cost = (src == GCS) ? 0.0 : c;
        n.nextHop = nh;
        n.hops = (src == GCS) ? 0 : h;
        n.lastAdT = t;
        if (n.lastT == -INF)
        {
            n.lastT = t;
        }
    }

    bool ObserveLinks(const std::set<int>& up)
    {
        bool changed = !localLinks.has_value() || *localLinks != up;
        localLinks = up;
        return changed;
    }

    bool LinkAvailable(int peer) const
    {
        return peer >= 0 && (!localLinks.has_value() || localLinks->count(peer));
    }

    bool Update(double t)
    {
        int best = -1;
        double bestCost = INF;
        int bestHops = 0;
        for (auto& kv : nb)
        {
            const Neighbour& n = kv.second;
            if (!LinkAvailable(n.id) || !n.Fresh(t, g.staleS) || n.pdr < g.minUsablePdr)
            {
                continue;
            }
            if (!std::isfinite(n.cost) || n.nextHop == id)
            {
                continue;
            }
            if (n.id != GCS && n.hops + 1 > g.maxHops)
            {
                continue;
            }
            double total = n.cost + LinkCost(n.pdr);
            if (total < bestCost)
            {
                best = n.id;
                bestCost = total;
                bestHops = (n.id == GCS ? 0 : n.hops) + 1;
            }
        }
        auto cit = nb.find(nextHop);
        if (best >= 0 && cit != nb.end() && nextHop != best)
        {
            const Neighbour& cur = cit->second;
            if (LinkAvailable(cur.id) && cur.Fresh(t, g.staleS) && cur.pdr >= g.minUsablePdr &&
                std::isfinite(cur.cost) && cur.nextHop != id && cur.cost < bestCost && cur.hops + 1 <= g.maxHops)
            {
                double keep = cur.cost + LinkCost(cur.pdr);
                if (keep <= bestCost * (1.0 + g.hysteresis))
                {
                    best = cur.id;
                    bestCost = keep;
                    bestHops = (cur.id == GCS ? 0 : cur.hops) + 1;
                }
            }
        }
        bool changed = best != nextHop;
        nextHop = best;
        cost = bestCost;
        hops = bestHops;
        if (changed)
        {
            changes++;
        }
        return changed;
    }

    bool Connected() const
    {
        return nextHop >= 0 && cost < INF;
    }
};

// --------------------------------------------------------------------------------------
// Statistics
// --------------------------------------------------------------------------------------
struct E2E
{
    int kind, src, dst, hops;
    double latency;
    uint8_t attempt;
};

struct ReportStat
{
    int poi = -1;
    int uav = -1;
    double detectT = -1;
    double firstRx = -1;
    int hops = -1;
    int attempts = 0;
    double ackT = -1;
    double routeHopsAtDetect = -1;
    bool connectedAtDetect = false;
};

struct Stats
{
    std::vector<E2E> e2e;
    std::map<int, ReportStat> reports;
    std::map<std::string, uint64_t> txByKind, txBytesByKind;
    uint64_t forwarded = 0, ttlDropped = 0, undeliverable = 0, dup = 0, retx = 0;
    uint64_t macTxDrop = 0, phyRxDropped = 0;
    // reliable frames
    uint64_t reliableSent = 0, reliableAcked = 0;
    std::vector<double> ackLatency;
    // unicast STATUS to GCS: created vs delivered
    uint64_t ustatusTx = 0, ustatusRx = 0;
    // per UAV: last time GCS heard it, route connected samples
    std::vector<double> connSamples, connTrue;
    std::vector<std::vector<double>> gcsHeard; // times the GCS received any frame originated by uav
};

static Stats st;

// --------------------------------------------------------------------------------------
// radio_endpoint.py + companion.py / gcs.py radio behaviour
// --------------------------------------------------------------------------------------
struct OutboxEntry
{
    int dst;
    Frame proto;
    double firstT;
    int attempt;
    double nextT;
};

class StackNode;
static std::vector<StackNode*> gNodes;
static NodeContainer gNc;
static Ipv4InterfaceContainer gIfs;
static std::vector<bool> gDead, gOutage;

class StackNode
{
  public:
    int id;
    bool isGcs;
    bool enabled = true;
    RouteTable route;
    Ptr<Socket> sock;
    uint32_t seqCtr = 0, beaconSeq = 0, msgCtr = 0;
    std::map<uint32_t, OutboxEntry> outbox; // ordered by msgId (insertion order)
    std::map<std::pair<int, uint32_t>, double> seenMsgs;
    std::map<int, std::pair<int, double>> reverse;
    double lastGcsHb = -1e9;
    bool linkOk = false;
    uint32_t statusTick = 0;
    uint64_t forwarded = 0;

    StackNode(int i)
        : id(i),
          isGcs(i == GCS)
    {
        route.id = i;
    }

    double Now() const
    {
        return Simulator::Now().GetSeconds();
    }

    // ---------------- next hop (companion._next_hop / gcs._next_hop)
    int ReverseHop(int nodeId, double t)
    {
        auto it = reverse.find(nodeId);
        if (it == reverse.end() || t - it->second.second > g.reverseTtlS)
        {
            return -1;
        }
        return it->second.first;
    }

    int NextHop(int finalDst)
    {
        if (finalDst == BCAST)
        {
            return BCAST;
        }
        double t = Now();
        auto it = route.nb.find(finalDst);
        if (it != route.nb.end() && route.LinkAvailable(finalDst) && it->second.Fresh(t, g.staleS) &&
            it->second.pdr >= g.minUsablePdr)
        {
            return finalDst;
        }
        if (isGcs)
        {
            int back = ReverseHop(finalDst, t);
            return route.LinkAvailable(back) ? back : -1;
        }
        if (finalDst == GCS)
        {
            return route.nextHop;
        }
        int back = ReverseHop(finalDst, t);
        return route.LinkAvailable(back) ? back : route.nextHop;
    }

    // ---------------- sending
    void Air(Frame& f)
    {
        Ptr<Packet> p = Encode(f);
        Ipv4Address to = f.dst == BCAST ? Ipv4Address("255.255.255.255") : gIfs.GetAddress(f.dst);
        sock->SendTo(p, 0, InetSocketAddress(to, 7000));
        st.txByKind[KindName(f.kind)]++;
        st.txBytesByKind[KindName(f.kind)] += p->GetSize();
    }

    uint32_t Send(int dst, Frame proto, bool reliable)
    {
        if (!enabled)
        {
            return 0;
        }
        proto.stamp = proto.stamp > 0 ? proto.stamp : Now();
        proto.msgId = 0;
        if (reliable)
        {
            msgCtr++;
            proto.msgId = (uint32_t(id) << 24) | msgCtr;
            outbox[proto.msgId] = OutboxEntry{dst, proto, Now(), 1, Now() + g.retryS};
            st.reliableSent++;
        }
        Emit(dst, proto, 1);
        return proto.msgId;
    }

    bool Emit(int finalDst, Frame f, int attempt)
    {
        int hop = finalDst == BCAST ? BCAST : NextHop(finalDst);
        if (hop < 0)
        {
            st.undeliverable++;
            return false;
        }
        seqCtr++;
        f.src = id;
        f.dst = hop;
        f.finalDst = finalDst;
        if (finalDst == BCAST)
        {
            beaconSeq++;
            f.seq = beaconSeq;
        }
        else
        {
            f.seq = seqCtr;
        }
        f.attempt = std::min(attempt, 255);
        f.hops = 0;
        f.ttl = std::max(8, g.maxHops);
        f.route = {uint8_t(id)};
        Air(f);
        return true;
    }

    void Tick()
    {
        Simulator::Schedule(Seconds(0.2), &StackNode::Tick, this);
        if (!enabled)
        {
            return;
        }
        double t = Now();
        for (auto& kv : outbox)
        {
            OutboxEntry& e = kv.second;
            if (t >= e.nextT)
            {
                e.attempt++;
                double backoff = std::min(g.retryS * std::pow(1.5, e.attempt - 2), g.maxRetryS);
                e.nextT = t + backoff;
                if (Emit(e.dst, e.proto, e.attempt))
                {
                    st.retx++;
                }
                if (e.proto.kind == POI_REPORT && st.reports.count(e.proto.poi))
                {
                    st.reports[e.proto.poi].attempts = e.attempt;
                }
            }
        }
    }

    void Flush()
    {
        double t = Now();
        for (auto& kv : outbox)
        {
            kv.second.nextT = t;
        }
    }

    // ---------------- receiving
    void OnRx(Ptr<Socket> s)
    {
        Ptr<Packet> p;
        Address from;
        while ((p = s->RecvFrom(from)))
        {
            Frame f;
            if (!enabled || !Decode(p, f))
            {
                continue;
            }
            if (f.dst != BCAST && f.dst != id)
            {
                continue;
            }
            Receive(f);
        }
    }

    void Receive(Frame& f)
    {
        double t = Now();
        if (gViz && f.dst != BCAST)
        {
            int from = f.route.empty() ? f.src : f.route.back();
            *gViz << "rx," << F(t, 4) << "," << KindName(f.kind) << "," << from << "," << id << "," << int(f.src)
                  << "," << int(f.finalDst) << "," << int(f.attempt) << "," << f.poi << "\n";
        }
        // on_any: measure the neighbour from its direct broadcasts
        if (f.hops == 0 && f.src != id && f.finalDst == BCAST)
        {
            route.OnFrame(f.src, f.seq, t);
        }
        // reverse-path learning
        if (f.src != id && !f.route.empty() && f.route.back() != id)
        {
            reverse[f.src] = {f.route.back(), t};
        }
        int fin = f.finalDst;
        if (fin != BCAST && fin != id)
        {
            Forward(f, fin);
            return;
        }
        if (f.kind == ACK)
        {
            auto it = outbox.find(f.ackFor);
            if (it != outbox.end())
            {
                st.reliableAcked++;
                double lat = t - it->second.firstT;
                st.ackLatency.push_back(lat);
                if (it->second.proto.kind == POI_REPORT && st.reports.count(it->second.proto.poi))
                {
                    auto& r = st.reports[it->second.proto.poi];
                    r.ackT = t;
                    r.attempts = it->second.attempt;
                }
                outbox.erase(it);
            }
            return;
        }
        if (f.msgId)
        {
            Frame a;
            a.kind = ACK;
            a.ackFor = f.msgId;
            a.bodySize = g.szAck;
            a.stamp = t;
            Emit(f.src, a, 1);
            auto key = std::make_pair(int(f.src), f.msgId);
            if (seenMsgs.count(key))
            {
                st.dup++;
                return;
            }
            seenMsgs[key] = t;
        }
        if (f.finalDst != BCAST)
        {
            st.e2e.push_back(E2E{f.kind, f.src, id, f.hops, t - f.stamp, f.attempt});
        }
        if (isGcs)
        {
            GcsOnRadio(f);
        }
        else
        {
            UavOnRadio(f);
        }
    }

    void Forward(Frame f, int fin)
    {
        if (f.ttl <= 1)
        {
            st.ttlDropped++;
            return;
        }
        for (size_t i = 0; i + 1 < f.route.size(); i++)
        {
            if (f.route[i] == id)
            {
                st.dup++;
                return;
            }
        }
        int hop = NextHop(fin);
        if (hop < 0 || hop == f.src)
        {
            st.undeliverable++;
            return;
        }
        f.dst = hop;
        f.hops = std::min(int(f.hops) + 1, 255);
        f.ttl = f.ttl - 1;
        f.route.push_back(id);
        Air(f);
        st.forwarded++;
        forwarded++;
    }

    // ---------------- companion
    void UavOnRadio(const Frame& f)
    {
        double t = Now();
        if (f.kind == HEARTBEAT && f.src == GCS)
        {
            lastGcsHb = t;
            route.OnAdvert(GCS, 0.0, -1, 0, t);
        }
        else if (f.kind == STATUS && f.src != GCS && f.finalDst == BCAST)
        {
            route.OnAdvert(f.src, f.advCost, f.advNextHop, f.advHops, t);
        }
    }

    void BroadcastStatus()
    {
        Simulator::Schedule(Seconds(g.statusPeriod), &StackNode::BroadcastStatus, this);
        if (!enabled)
        {
            return;
        }
        Frame s;
        s.kind = STATUS;
        s.bodySize = g.szStatus;
        s.advCost = std::isfinite(route.cost) ? route.cost : INF;
        s.advNextHop = route.nextHop;
        s.advHops = route.hops;
        Send(BCAST, s, false);
        statusTick++;
        if (route.Connected() && route.nextHop != GCS && statusTick % 2 == 0)
        {
            Frame u = s;
            u.stamp = Now();
            if (Send(GCS, u, false) == 0)
            {
            }
            st.ustatusTx++;
        }
    }

    void RouteTick()
    {
        Simulator::Schedule(Seconds(0.5), &StackNode::RouteTick, this);
        if (!enabled)
        {
            return;
        }
        double t = Now();
        bool was = route.Connected();
        route.Update(t);
        if (route.Connected() && !was)
        {
            Flush();
        }
        // _update_link: GCS heartbeat heard within lost_link_s
        bool ok = (t - lastGcsHb) < g.lostLinkS;
        if (ok != linkOk)
        {
            if (ok)
            {
                Flush();
            }
            linkOk = ok;
        }
        if (t > 30)
        {
            st.connSamples[id] += 1;
            st.connTrue[id] += route.Connected() ? 1 : 0;
        }
    }

    void Detect(int poi)
    {
        if (!enabled)
        {
            return;
        }
        ReportStat& r = st.reports[poi];
        if (r.detectT >= 0)
        {
            return;
        }
        r.poi = poi;
        r.uav = id;
        r.detectT = Now();
        if (gViz)
        {
            *gViz << "detect," << F(Now(), 4) << "," << id << "," << poi << "\n";
        }
        r.connectedAtDetect = route.Connected();
        r.routeHopsAtDetect = route.hops;
        Frame f;
        f.kind = POI_REPORT;
        f.poi = poi;
        f.bodySize = g.szReport;
        f.stamp = Now();
        Send(GCS, f, true);
        r.attempts = 1;
    }

    void TaskDone(int poi)
    {
        Frame f;
        f.kind = TASK_DONE;
        f.poi = poi;
        f.bodySize = g.szTaskDone;
        Send(GCS, f, true);
    }

    // ---------------- gcs
    void Heartbeat()
    {
        Simulator::Schedule(Seconds(g.heartbeatS), &StackNode::Heartbeat, this);
        route.Update(Now());
        Frame h;
        h.kind = HEARTBEAT;
        h.bodySize = g.szHeartbeat;
        h.advCost = 0;
        Send(BCAST, h, false);
    }

    void GcsRouteTick()
    {
        Simulator::Schedule(Seconds(0.5), &StackNode::GcsRouteTick, this);
        route.Update(Now());
    }

    void GcsOnRadio(const Frame& f)
    {
        double t = Now();
        if (f.src < st.gcsHeard.size())
        {
            st.gcsHeard[f.src].push_back(t);
        }
        if (f.kind == STATUS)
        {
            if (f.finalDst == BCAST)
            {
                route.OnAdvert(f.src, f.advCost, f.advNextHop, f.advHops, t);
            }
            else
            {
                st.ustatusRx++;
            }
        }
        else if (f.kind == POI_REPORT)
        {
            auto it = st.reports.find(f.poi);
            if (it != st.reports.end() && it->second.firstRx < 0)
            {
                it->second.firstRx = t;
                it->second.hops = f.hops;
            }
            Frame c;
            c.kind = POI_CONFIRMED;
            c.poi = f.poi;
            c.bodySize = g.szConfirmed;
            Send(f.src, c, true);
        }
    }

    void SendTasks(int uav)
    {
        if (!enabled || gDead[uav])
        {
            return;
        }
        Frame f;
        f.kind = TASKS;
        f.bodySize = g.szTasks;
        Send(uav, f, true);
    }
};

static void
NodeRx(Ptr<Socket> s)
{
    gNodes[s->GetNode()->GetId()]->OnRx(s);
}

// radio_net's 2 Hz network_state -> observe_links on every node (geometric 100 m view)
static void
LinkOracle()
{
    Simulator::Schedule(Seconds(0.5), &LinkOracle);
    uint32_t n = gNodes.size();
    std::vector<Vector> pos(n);
    for (uint32_t i = 0; i < n; i++)
    {
        pos[i] = gNc.Get(i)->GetObject<MobilityModel>()->GetPosition();
    }
    for (uint32_t a = 0; a < n; a++)
    {
        if (!gNodes[a]->enabled)
        {
            continue;
        }
        std::set<int> up;
        for (uint32_t b = 0; b < n; b++)
        {
            if (a == b || gDead[b] || gOutage[b] || gOutage[a])
            {
                continue;
            }
            if (CalculateDistance(pos[a], pos[b]) <= g.maxRange)
            {
                up.insert(b);
            }
        }
        if (gNodes[a]->route.ObserveLinks(up) && !gNodes[a]->isGcs)
        {
            gNodes[a]->route.Update(Simulator::Now().GetSeconds());
        }
    }
}

static std::vector<Ptr<RateErrorModel>> gEm;
static std::vector<bool> gJammed;

static bool
JamActive(double t)
{
    return g.jamR > 0 && t >= g.jamStart && t < g.jamEnd;
}

static bool
BerActive(double t)
{
    return g.ber > 0 && (g.berStart < 0 || (t >= g.berStart && t < g.berEnd));
}

// re-evaluate every receiver's bit error rate: global BER window + interference zone
static void
ErrorTick()
{
    Simulator::Schedule(Seconds(0.25), &ErrorTick);
    double t = Simulator::Now().GetSeconds();
    gJammed.assign(gEm.size(), false);
    for (uint32_t i = 0; i < gEm.size(); i++)
    {
        double r = BerActive(t) ? g.ber : 0.0;
        Vector p = gNc.Get(i)->GetObject<MobilityModel>()->GetPosition();
        if (JamActive(t) && std::hypot(p.x - g.jamX, p.y - g.jamY) <= g.jamR)
        {
            r = std::max(r, g.jamBer);
            gJammed[i] = true;
        }
        gEm[i]->SetRate(r);
    }
}

static void
VizTick()
{
    Simulator::Schedule(Seconds(1.0), &VizTick);
    double t = Simulator::Now().GetSeconds();
    for (auto* n : gNodes)
    {
        Vector p = gNc.Get(n->id)->GetObject<MobilityModel>()->GetPosition();
        *gViz << "nh," << F(t, 1) << "," << n->id << "," << n->route.nextHop << "," << F(n->route.cost, 2) << ","
              << n->route.hops << "," << (n->enabled ? 1 : 0) << "," << F(p.x, 1) << "," << F(p.y, 1) << ","
              << F(p.z, 1) << "," << n->outbox.size() << ",";
        auto it = n->route.nb.find(n->route.nextHop);
        *gViz << (it != n->route.nb.end() ? F(it->second.pdr, 3) : std::string("")) << "\n";
    }
    uint64_t rc = 0;
    for (auto* n : gNodes)
    {
        rc += n->route.changes;
    }
    *gViz << "ctr," << F(t, 1) << "," << st.ustatusTx << "," << st.ustatusRx << "," << st.retx << "," << st.forwarded << ","
          << st.macTxDrop << "," << st.phyRxDropped << "," << rc << "," << st.reliableSent << "," << st.reliableAcked
          << "\n";
}

static void
DebugDump()
{
    Simulator::Schedule(Seconds(2.0), &DebugDump);
    double t = Simulator::Now().GetSeconds();
    std::ostringstream o;
    o << "t=" << t;
    for (auto* n : gNodes)
    {
        Vector p = gNc.Get(n->id)->GetObject<MobilityModel>()->GetPosition();
        o << " | " << n->id << (gDead[n->id] ? "X" : "") << "->" << n->route.nextHop << " c" << F(n->route.cost, 1)
          << " h" << n->route.hops << " ob" << n->outbox.size() << " (" << int(p.x) << "," << int(p.y) << ")";
    }
    std::cerr << o.str() << std::endl;
}

static void
SetRadio(uint32_t node, bool on)
{
    Ptr<WifiNetDevice> wd = DynamicCast<WifiNetDevice>(gNc.Get(node)->GetDevice(0));
    if (on)
    {
        wd->GetPhy()->ResumeFromOff();
    }
    else
    {
        wd->GetPhy()->SetOffMode();
    }
}

static void
Kill(uint32_t node)
{
    if (gViz)
    {
        *gViz << "kill," << F(Simulator::Now().GetSeconds(), 4) << "," << node << "\n";
    }
    gDead[node] = true;
    gNodes[node]->enabled = false;
    SetRadio(node, false);
}

static void
OutageStart(uint32_t node)
{
    if (gViz)
    {
        *gViz << "outage," << F(Simulator::Now().GetSeconds(), 4) << "," << node << ",1\n";
    }
    gOutage[node] = true;
    gNodes[node]->enabled = false;
    SetRadio(node, false);
}

static void
OutageEnd(uint32_t node)
{
    if (gViz)
    {
        *gViz << "outage," << F(Simulator::Now().GetSeconds(), 4) << "," << node << ",0\n";
    }
    gOutage[node] = false;
    gNodes[node]->enabled = true;
    SetRadio(node, true);
}

// --------------------------------------------------------------------------------------
// Built-in gc1 plan (relay_plan.py anchors + straight-line chain moves)
// --------------------------------------------------------------------------------------
struct Target
{
    Vector p;
    double appear;
    std::string name;
    int relaysNeeded = 0;
    double reachedT = -1;
    bool skipped = false;
};

struct PlanEvent
{
    double t;
    int type; // 0 detect, 1 task done, 2 tasks to all
    int uav;
    int poi;
};

struct Plan
{
    std::vector<std::vector<Vector>> pos; // [step][node]
    double dt = 0.5;
    std::vector<PlanEvent> events;
    std::vector<Target> targets;
    int surveyor = 0;
    std::vector<int> surveyors;
    struct Assign
    {
        double t;
        int kind; // 0 surveyor -> PoI, 1 relay -> PoI anchor, 2 surveyor ferries report, 3 relay released, 4 PoI done
        int uav;
        int poi;
        double x, y;
    };
    std::vector<Assign> assigns;
};

static AnimationInterface* gAnim = nullptr;
static std::vector<Target> gAnimTargets;
static std::vector<bool> gAnimSurv;
static std::vector<uint32_t> gAnimPoiNodes;
static int gAnimJamNode = -1;
static uint32_t gCtrOutbox = 0, gCtrFwd = 0, gCtrHops = 0, gCtrCost = 0;
static std::ofstream gRoutesXml; // NetAnim routing file with the team's ETX route tables (Stats > Routing)

static void
WriteRoutesXml(double t)
{
    if (!gRoutesXml.is_open())
    {
        return;
    }
    auto nm = [](int k) { return k == GCS ? std::string("GCS") : "U" + std::to_string(k); };
    for (auto* n : gNodes)
    {
        const RouteTable& r = n->route;
        std::ostringstream o;
        o << nm(n->id) << " at t=" << t << " s, ETX distance-vector (routing.py)&#10;";
        if (n->id == GCS)
        {
            o << "destination itself (cost 0)&#10;";
        }
        else if (r.Connected())
        {
            o << "route to GCS: next hop " << nm(r.nextHop) << ", " << r.hops << " hop(s), ETX cost " << std::fixed
              << std::setprecision(2) << r.cost << "&#10;";
        }
        else
        {
            o << "route to GCS: NONE&#10;";
        }
        o << "route changes so far: " << r.changes << ", frames waiting: " << n->outbox.size() << "&#10;&#10;";
        o << "Neighbour   PDR    link ETX  adv. cost  adv. hops  via&#10;";
        for (auto& kv : r.nb)
        {
            const Neighbour& b = kv.second;
            if (t - b.lastT > 10)
            {
                continue;
            }
            char line[160];
            std::snprintf(line, sizeof(line), "%-10s  %4.2f   %7.2f   %8.2f   %8d   %s&#10;", nm(b.id).c_str(), b.pdr,
                          r.LinkCost(b.pdr), std::isfinite(b.cost) ? b.cost : -1.0, b.hops,
                          b.nextHop < 0 ? "-" : nm(b.nextHop).c_str());
            o << line;
        }
        gRoutesXml << "<rt t=\"" << t << "\" id=\"" << n->id << "\" info=\"" << o.str() << "\" />\n";
    }
}

// NetAnim: colour, size and a short live label per node, once a second
static void
AnimTick()
{
    Simulator::Schedule(Seconds(1.0), &AnimTick);
    double t = Simulator::Now().GetSeconds();
    AnimationInterface* a = gAnim;
    if ((int)t % 2 == 0)
    {
        WriteRoutesXml(t);
    }
    for (auto* n : gNodes)
    {
        int k = n->id;
        bool jam = k < (int)gJammed.size() && gJammed[k];
        std::ostringstream d;
        if (k == GCS)
        {
            a->UpdateNodeColor(k, 0, 200, 90);
            a->UpdateNodeSize(k, 22, 22);
            d << "GROUND STATION (GCS)";
        }
        else
        {
            bool sv = k < (int)gAnimSurv.size() && gAnimSurv[k];
            d << "Drone U" << k << (sv ? " (surveyor)" : "");
            if (gDead[k])
            {
                a->UpdateNodeColor(k, 230, 30, 40);
                d << " - FAILED (killed)";
            }
            else if (gOutage[k])
            {
                a->UpdateNodeColor(k, 120, 120, 120);
                d << " - RADIO OUTAGE";
            }
            else
            {
                if (jam)
                {
                    a->UpdateNodeColor(k, 190, 60, 230);
                    d << " - JAMMED";
                }
                else if (sv)
                {
                    a->UpdateNodeColor(k, 255, 150, 30);
                }
                else
                {
                    a->UpdateNodeColor(k, 40, 120, 255);
                }
                if (n->route.Connected())
                {
                    d << ": talks to GCS via " << (n->route.nextHop == GCS ? std::string("direct link") : "U" + std::to_string(n->route.nextHop))
                      << ", " << n->route.hops << " hop" << (n->route.hops > 1 ? "s" : "");
                }
                else
                {
                    d << ": NO ROUTE to GCS";
                }
                if (!n->outbox.empty())
                {
                    d << ", " << n->outbox.size() << " msgs waiting";
                }
            }
            a->UpdateNodeSize(k, sv ? 18 : 14, sv ? 18 : 14);
        }
        a->UpdateNodeDescription(k, d.str());
        a->UpdateNodeCounter(gCtrOutbox, k, n->outbox.size());
        a->UpdateNodeCounter(gCtrFwd, k, n->forwarded);
        a->UpdateNodeCounter(gCtrHops, k, n->route.Connected() ? n->route.hops : 0);
        a->UpdateNodeCounter(gCtrCost, k, std::isfinite(n->route.cost) ? n->route.cost : -1);
    }
    for (size_t i = 0; i < gAnimPoiNodes.size() && i < gAnimTargets.size(); i++)
    {
        uint32_t id = gAnimPoiNodes[i];
        const Target& tg = gAnimTargets[i];
        auto it = st.reports.find(i);
        std::ostringstream d;
        d << "Point of interest " << tg.name;
        if (tg.appear > t)
        {
            a->UpdateNodeColor(id, 90, 90, 90);
            d << " (not appeared yet)";
        }
        else if (it == st.reports.end() || it->second.detectT < 0)
        {
            a->UpdateNodeColor(id, 200, 180, 60);
            d << ": waiting for a drone";
        }
        else if (it->second.firstRx < 0)
        {
            a->UpdateNodeColor(id, 255, 230, 0);
            d << ": FOUND, report on its way";
        }
        else
        {
            double l = it->second.firstRx - it->second.detectT;
            bool ok = l <= 10;
            a->UpdateNodeColor(id, ok ? 0 : 230, ok ? 220 : 40, ok ? 90 : 40);
            d << ": FOUND, report reached GCS in " << F(l, 2) << " s" << (ok ? "" : " (LATE)");
        }
        a->UpdateNodeSize(id, 22, 22);
        a->UpdateNodeDescription(id, d.str());
    }
    if (gAnimJamNode >= 0)
    {
        bool on = JamActive(t);
        a->UpdateNodeColor(gAnimJamNode, on ? 255 : 90, on ? 0 : 90, on ? 120 : 90);
        a->UpdateNodeSize(gAnimJamNode, 8, 8);
        std::ostringstream jd;
        jd << (on ? "JAMMER ON" : "jammer off") << " (" << g.jamR << " m)";
        a->UpdateNodeDescription(gAnimJamNode, jd.str());
    }
}

static double
HDist(const Vector& a, const Vector& b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

static std::vector<Vector>
ChainPoints(const Vector& gcs, const Vector& target)
{
    double hop = g.maxRange * 0.9; // range_for_pdr(0.85) = R_COMM * spacing_safety
    double gcsReach = g.maxRange;
    double climb = std::fabs(g.relayAlt - gcs.z);
    double first = std::sqrt(std::max(gcsReach * gcsReach - climb * climb, 1.0)) * 0.9;
    double d = HDist(gcs, target);
    std::vector<Vector> out;
    if (d <= first)
    {
        return out;
    }
    int n = (int)std::ceil((d - first) / hop - 1e-9);
    n = std::min(n, 14);
    double scale = d / (first + n * hop);
    double ux = (target.x - gcs.x) / d, uy = (target.y - gcs.y) / d;
    for (int i = 0; i < n; i++)
    {
        double s = scale * (first + i * hop);
        out.emplace_back(gcs.x + ux * s, gcs.y + uy * s, g.relayAlt);
    }
    return out;
}

static Plan
BuildPlan()
{
    Plan pl;
    const uint32_t N = g.nUav;
    const Vector gcs = GcsPos();
    pl.surveyor = N; // last UAV surveys, the others relay (GCS assigns roles; any works)
    std::vector<Vector> pad(N + 1, gcs), park(N + 1, gcs);
    for (uint32_t k = 1; k <= N; k++)
    {
        int col = (k - 1) / 6, row = (k - 1) % 6;
        pad[k] = Vector(gcs.x + 9 - 6 * col, gcs.y - 15 + 6 * row, 0);
        park[k] = Vector(pad[k].x, pad[k].y, (int)k == pl.surveyor ? g.surveyAlt : g.relayAlt);
    }

    // targets: T10 fixed, 9 seeded
    Ptr<UniformRandomVariable> u = CreateObject<UniformRandomVariable>();
    u->SetStream(500);
    pl.targets.push_back(Target{Vector(485, 485, g.surveyAlt), 0.0, "T10"});
    for (uint32_t i = 0; i < g.nTargets; i++)
    {
        Target t;
        t.p = Vector(u->GetValue(-485, 485), u->GetValue(-485, 485), g.surveyAlt);
        t.appear = i < g.atStart ? 0.0 : u->GetValue(30, g.poiWindow);
        t.name = "T" + std::to_string(i + 1);
        pl.targets.push_back(t);
    }
    for (auto& t : pl.targets)
    {
        t.relaysNeeded = ChainPoints(gcs, t.p).size();
    }

    std::vector<Vector> cur = pad;
    cur[0] = gcs;
    std::vector<bool> dead(N + 1, false);
    // leg
    std::vector<Vector> legFrom = cur, legTo = cur;
    double legStart = 0, legDur = 0;
    auto startLeg = [&](double t, const std::vector<Vector>& to, double speed) {
        legFrom = cur;
        legTo = to;
        legStart = t;
        legDur = 0;
        for (uint32_t k = 1; k <= N; k++)
        {
            if (dead[k])
            {
                legTo[k] = cur[k];
            }
            double h = HDist(legFrom[k], legTo[k]);
            double v = std::fabs(legTo[k].z - legFrom[k].z);
            legDur = std::max(legDur, std::max(h / speed, v / g.climbRate));
        }
        legDur = std::max(legDur, 0.5);
        pl.events.push_back(PlanEvent{t, 2, -1, -1});
    };
    // takeoff
    std::vector<Vector> up = park;
    up[0] = gcs;
    startLeg(0.0, up, g.speed);
    enum Phase
    {
        TAKEOFF,
        WAIT,
        MOVE,
        SURVEY,
        RETURN,
        LAND,
        DONE
    } phase = TAKEOFF;
    int curT = -1;
    double surveyEnd = 0;
    std::set<int> visited;
    bool replanPending = g.killUav > 0 && g.killTime >= 0;

    auto relaysAlive = [&]() {
        std::vector<int> r;
        for (uint32_t k = 1; k <= N; k++)
        {
            if ((int)k != pl.surveyor && !dead[k])
            {
                r.push_back(k);
            }
        }
        return r;
    };
    auto chainTo = [&](int ti, std::vector<Vector>& to) {
        std::vector<int> rel = relaysAlive();
        std::vector<Vector> pts = ChainPoints(gcs, pl.targets[ti].p);
        if (pts.size() > rel.size())
        {
            return false;
        }
        to = park;
        to[0] = gcs;
        {
            // relay_plan.py RelayPlanner.assign: anchors farthest from the target choose
            // first; cheapest by travel time; a relay already on station within 25 m of an
            // anchor gets the 30 s stickiness bonus (batteries treated as full)
            std::vector<size_t> order(pts.size());
            for (size_t i = 0; i < pts.size(); i++)
            {
                order[i] = i;
            }
            const Vector& tp = pl.targets[ti].p;
            // repo code: sorted(points, key=-dist(p, target)) -> anchors NEAREST THE GCS pick first.
            // The docstring says "anchors farthest from the GCS choose first"; --assign=fixed does that.
            if (g.assign == "fixed")
            {
                std::stable_sort(order.begin(), order.end(),
                                 [&](size_t a, size_t b) { return HDist(pts[a], gcs) > HDist(pts[b], gcs); });
            }
            else
            {
                std::stable_sort(order.begin(), order.end(),
                                 [&](size_t a, size_t b) { return HDist(pts[a], tp) > HDist(pts[b], tp); });
            }
            std::set<int> used;
            for (size_t oi : order)
            {
                int best = -1;
                double bestCost = INF;
                for (int k : rel)
                {
                    if (used.count(k))
                    {
                        continue;
                    }
                    double cost = HDist(cur[k], pts[oi]) / g.speed;
                    bool onStation = HDist(cur[k], park[k]) > 25.0 && std::fabs(cur[k].z - g.relayAlt) < 5;
                    if (onStation && HDist(cur[k], pts[oi]) <= 25.0)
                    {
                        cost -= 30.0;
                    }
                    if (cost < bestCost)
                    {
                        best = k;
                        bestCost = cost;
                    }
                }
                used.insert(best);
                to[best] = pts[oi];
            }
        }
        to[pl.surveyor] = pl.targets[ti].p;
        return true;
    };
    auto pickNext = [&](double t) {
        for (size_t i = 0; i < pl.targets.size(); i++)
        {
            if (!visited.count(i) && !pl.targets[i].skipped && pl.targets[i].appear <= t)
            {
                std::vector<Vector> to;
                if (chainTo(i, to))
                {
                    return (int)i;
                }
                pl.targets[i].skipped = true; // more relays than the fleet has
            }
        }
        return -1;
    };

    uint32_t steps = (uint32_t)(g.simTime / pl.dt) + 1;
    for (uint32_t s = 0; s < steps; s++)
    {
        double t = s * pl.dt;
        // current positions from the leg
        double a = legDur > 0 ? std::min(1.0, (t - legStart) / legDur) : 1.0;
        for (uint32_t k = 1; k <= N; k++)
        {
            if (dead[k])
            {
                continue;
            }
            cur[k] = Vector(legFrom[k].x + a * (legTo[k].x - legFrom[k].x),
                            legFrom[k].y + a * (legTo[k].y - legFrom[k].y),
                            legFrom[k].z + a * (legTo[k].z - legFrom[k].z));
        }
        bool legDone = a >= 1.0;

        if (g.killUav > 0 && g.killTime >= 0 && t >= g.killTime)
        {
            dead[g.killUav] = true;
        }
        // GCS notices the failure after fail_timeout and re-plans the chain
        if (replanPending && t >= g.killTime + g.failTimeout && phase != RETURN && phase != LAND && phase != DONE)
        {
            replanPending = false;
            if (curT >= 0 && (phase == MOVE || phase == SURVEY))
            {
                std::vector<Vector> to;
                if (chainTo(curT, to))
                {
                    startLeg(t, to, g.speed);
                    phase = MOVE;
                }
                else
                {
                    pl.targets[curT].skipped = true;
                    phase = WAIT;
                }
            }
        }

        // mission end: return to the apron
        if (phase != RETURN && phase != LAND && phase != DONE)
        {
            double far = 0;
            for (uint32_t k = 1; k <= N; k++)
            {
                if (!dead[k])
                {
                    far = std::max(far, HDist(cur[k], park[k]));
                }
            }
            if (t + far / g.speed + 20 >= g.missionTime)
            {
                std::vector<Vector> to = park;
                to[0] = gcs;
                startLeg(t, to, g.speed);
                phase = RETURN;
            }
        }

        switch (phase)
        {
        case TAKEOFF:
            if (legDone)
            {
                phase = WAIT;
            }
            break;
        case WAIT: {
            int nt = pickNext(t);
            if (nt >= 0)
            {
                curT = nt;
                std::vector<Vector> to;
                chainTo(nt, to);
                startLeg(t, to, g.speed);
                phase = MOVE;
            }
            break;
        }
        case MOVE:
            if (legDone)
            {
                phase = SURVEY;
                if (pl.targets[curT].reachedT < 0)
                {
                    pl.targets[curT].reachedT = t;
                    pl.events.push_back(PlanEvent{t + g.detectDelay, 0, pl.surveyor, curT});
                }
                surveyEnd = t + g.surveyS;
            }
            break;
        case SURVEY:
            if (t >= surveyEnd)
            {
                pl.events.push_back(PlanEvent{t, 1, pl.surveyor, curT});
                visited.insert(curT);
                phase = WAIT;
            }
            break;
        case RETURN:
            if (legDone)
            {
                std::vector<Vector> to = pad;
                to[0] = gcs;
                startLeg(t, to, g.speed);
                phase = LAND;
            }
            break;
        case LAND:
            if (legDone)
            {
                phase = DONE;
            }
            break;
        case DONE:
            break;
        }
        pl.pos.push_back(cur);
    }
    return pl;
}

// --------------------------------------------------------------------------------------
// "assign" plan (the team's concept): every planning round the GCS first gives each open PoI
// to the nearest free surveyor, and only then places ONE relay per active PoI, at the point
// that links that PoI into the connected swarm. A surveyor whose PoI is still not connected
// when its survey ends flies its report back into range of the swarm (ferry).
// --------------------------------------------------------------------------------------
static Plan
BuildAssignPlan()
{
    Plan pl;
    const uint32_t N = g.nUav;
    const uint32_t S = std::max<uint32_t>(1, std::min<uint32_t>(g.nSurveyors, N - 1));
    const Vector gcs = GcsPos();
    const double LINK = g.maxRange * 0.9; // planned hop: R_COMM x 0.9 spacing safety (relay_plan.py)
    const double HANDOFF = 80.0; // ferry: come within this of a connected UAV
    const double climb = std::fabs(g.relayAlt - gcs.z);
    const double GCS_LINK = std::sqrt(std::max(g.maxRange * g.maxRange - climb * climb, 1.0)) * 0.9;
    std::vector<bool> isSurv(N + 1, false);
    for (uint32_t k = N - S + 1; k <= N; k++)
    {
        isSurv[k] = true;
        pl.surveyors.push_back(k);
    }
    pl.surveyor = N;
    std::vector<Vector> pad(N + 1, gcs), park(N + 1, gcs);
    for (uint32_t k = 1; k <= N; k++)
    {
        int col = (k - 1) / 6, row = (k - 1) % 6;
        pad[k] = Vector(gcs.x + 9 - 6 * col, gcs.y - 15 + 6 * row, 0);
        park[k] = Vector(pad[k].x, pad[k].y, isSurv[k] ? g.surveyAlt : g.relayAlt);
    }
    // same PoI field as the chain plan
    Ptr<UniformRandomVariable> ur = CreateObject<UniformRandomVariable>();
    ur->SetStream(500);
    pl.targets.push_back(Target{Vector(485, 485, g.surveyAlt), 0.0, "T10"});
    for (uint32_t i = 0; i < g.nTargets; i++)
    {
        Target t;
        t.p = Vector(ur->GetValue(-485, 485), ur->GetValue(-485, 485), g.surveyAlt);
        t.appear = i < g.atStart ? 0.0 : ur->GetValue(30, g.poiWindow);
        t.name = "T" + std::to_string(i + 1);
        pl.targets.push_back(t);
    }
    for (auto& t : pl.targets)
    {
        t.relaysNeeded = ChainPoints(gcs, t.p).size();
    }
    const size_t T = pl.targets.size();

    enum St
    {
        IDLE,
        MOVE,
        SURVEY,
        FERRY,
        HOLD
    };

    struct UavS
    {
        St st = IDLE;
        int poi = -1;
        Vector from, to;
        double t0 = 0, dur = 0, surveyEnd = 0;
        bool dead = false, noticed = false;
    };

    std::vector<UavS> u(N + 1);
    std::vector<Vector> cur = pad;
    cur[0] = gcs;
    auto go = [&](uint32_t k, double t, const Vector& to) {
        u[k].from = cur[k];
        u[k].to = to;
        u[k].t0 = t;
        u[k].dur = std::max({HDist(cur[k], to) / g.speed, std::fabs(to.z - cur[k].z) / g.climbRate, 0.5});
    };
    for (uint32_t k = 1; k <= N; k++)
    {
        go(k, 0.0, park[k]);
    }
    pl.events.push_back(PlanEvent{0.0, 2, -1, -1});
    std::vector<int> poiSurv(T, -1), poiRelay(T, -1);
    std::vector<bool> poiDone(T, false);
    bool changed = false, returning = false, landing = false;
    double lastTasks = 0;

    // positions connected to the GCS, using where each UAV is now (useCur) or is heading
    auto connectedSet = [&](bool useCur, int exclude) {
        std::vector<Vector> P{gcs};
        for (uint32_t k = 1; k <= N; k++)
        {
            if (u[k].dead || (int)k == exclude)
            {
                continue;
            }
            Vector q = useCur ? cur[k] : u[k].to;
            if (q.z < 5)
            {
                continue; // still on its pad
            }
            P.push_back(q);
        }
        std::vector<bool> in(P.size(), false);
        in[0] = true;
        std::vector<size_t> st{0};
        while (!st.empty())
        {
            size_t a = st.back();
            st.pop_back();
            for (size_t b = 0; b < P.size(); b++)
            {
                if (!in[b] && HDist(P[a], P[b]) <= ((a == 0 || b == 0) ? GCS_LINK : LINK))
                {
                    in[b] = true;
                    st.push_back(b);
                }
            }
        }
        std::vector<Vector> out;
        for (size_t i = 0; i < P.size(); i++)
        {
            if (in[i])
            {
                out.push_back(P[i]);
            }
        }
        return out;
    };
    auto nearest = [&](const std::vector<Vector>& C, const Vector& p) {
        Vector best = C[0];
        double bd = INF;
        for (auto& c : C)
        {
            double d = HDist(c, p);
            if (d < bd)
            {
                bd = d;
                best = c;
            }
        }
        return best;
    };
    auto toward = [&](const Vector& c, const Vector& p, double dist, double z) {
        double d = HDist(c, p);
        if (d < 1e-6)
        {
            return Vector(p.x, p.y, z);
        }
        double f = std::min(dist, d) / d;
        return Vector(c.x + f * (p.x - c.x), c.y + f * (p.y - c.y), z);
    };

    uint32_t steps = (uint32_t)(g.simTime / pl.dt) + 1;
    for (uint32_t s = 0; s < steps; s++)
    {
        double t = s * pl.dt;
        for (uint32_t k = 1; k <= N; k++)
        {
            if (u[k].dead)
            {
                continue;
            }
            double a = u[k].dur > 0 ? std::min(1.0, (t - u[k].t0) / u[k].dur) : 1.0;
            cur[k] = Vector(u[k].from.x + a * (u[k].to.x - u[k].from.x),
                            u[k].from.y + a * (u[k].to.y - u[k].from.y),
                            u[k].from.z + a * (u[k].to.z - u[k].from.z));
        }
        auto arrived = [&](uint32_t k) { return t >= u[k].t0 + u[k].dur; };

        if (g.killUav > 0 && g.killUav <= (int)N && g.killTime >= 0 && t >= g.killTime && !u[g.killUav].dead)
        {
            u[g.killUav].dead = true;
        }
        // the GCS notices a silent UAV after fail_timeout and frees its job for someone else
        for (uint32_t k = 1; k <= N; k++)
        {
            if (u[k].dead && !u[k].noticed && t >= g.killTime + g.failTimeout)
            {
                u[k].noticed = true;
                int i = u[k].poi;
                if (i >= 0 && !poiDone[i])
                {
                    if (isSurv[k] && poiSurv[i] == (int)k)
                    {
                        poiSurv[i] = -1;
                    }
                    if (!isSurv[k] && poiRelay[i] == (int)k)
                    {
                        poiRelay[i] = -1;
                    }
                    changed = true;
                }
            }
        }

        // mission end: everybody home
        if (!returning)
        {
            double far = 0;
            for (uint32_t k = 1; k <= N; k++)
            {
                if (!u[k].dead)
                {
                    far = std::max(far, HDist(cur[k], park[k]));
                }
            }
            if (t + far / g.speed + 20 >= g.missionTime)
            {
                returning = true;
                for (uint32_t k = 1; k <= N; k++)
                {
                    if (!u[k].dead)
                    {
                        go(k, t, park[k]);
                        u[k].st = IDLE;
                    }
                }
                changed = true;
            }
        }
        else if (!landing)
        {
            bool all = true;
            for (uint32_t k = 1; k <= N; k++)
            {
                all = all && (u[k].dead || arrived(k));
            }
            if (all)
            {
                landing = true;
                for (uint32_t k = 1; k <= N; k++)
                {
                    if (!u[k].dead)
                    {
                        go(k, t, pad[k]);
                    }
                }
            }
        }

        if (!returning)
        {
            for (uint32_t k = 1; k <= N; k++)
            {
                if (u[k].dead)
                {
                    continue;
                }
                int i = u[k].poi;
                if (u[k].st == MOVE && arrived(k))
                {
                    if (isSurv[k])
                    {
                        u[k].st = SURVEY;
                        u[k].surveyEnd = t + g.surveyS;
                        if (pl.targets[i].reachedT < 0)
                        {
                            pl.targets[i].reachedT = t;
                        }
                        pl.events.push_back(PlanEvent{t + g.detectDelay, 0, (int)k, i});
                    }
                    else
                    {
                        u[k].st = HOLD;
                    }
                }
                else if (u[k].st == SURVEY && t >= u[k].surveyEnd)
                {
                    pl.events.push_back(PlanEvent{t, 1, (int)k, i});
                    poiDone[i] = true;
                    pl.assigns.push_back({t, 4, (int)k, i, pl.targets[i].p.x, pl.targets[i].p.y});
                    int r = poiRelay[i];
                    if (r > 0 && !u[r].dead && u[r].poi == i)
                    {
                        u[r].poi = -1; // released: holds where it is until it is needed again
                        pl.assigns.push_back({t, 3, r, i, cur[r].x, cur[r].y});
                    }
                    u[k].poi = -1;
                    std::vector<Vector> C = connectedSet(true, k);
                    Vector c = nearest(C, cur[k]);
                    double lim = HDist(c, gcs) < 1 ? GCS_LINK : LINK;
                    if (HDist(c, cur[k]) <= lim)
                    {
                        u[k].st = IDLE; // its report had a live path
                    }
                    else
                    {
                        Vector h = toward(c, cur[k], HANDOFF, g.surveyAlt);
                        go(k, t, h);
                        u[k].st = FERRY;
                        pl.assigns.push_back({t, 2, (int)k, i, h.x, h.y});
                    }
                    changed = true;
                }
                else if (u[k].st == FERRY && arrived(k))
                {
                    u[k].st = IDLE;
                }
            }

            // planning round, once a second: 1) surveyors to PoIs, 2) then one relay per PoI
            if (std::fmod(t, 1.0) < 1e-9)
            {
                std::vector<size_t> open;
                for (size_t i = 0; i < T; i++)
                {
                    if (pl.targets[i].appear <= t && !poiDone[i] && poiSurv[i] < 0)
                    {
                        open.push_back(i);
                    }
                }
                std::stable_sort(open.begin(), open.end(), [&](size_t a, size_t b) {
                    return pl.targets[a].appear < pl.targets[b].appear;
                });
                for (size_t i : open)
                {
                    int best = -1;
                    double bd = INF;
                    for (uint32_t k = 1; k <= N; k++)
                    {
                        if (isSurv[k] && !u[k].dead && u[k].st == IDLE && u[k].poi < 0 && arrived(k))
                        {
                            double d = HDist(cur[k], pl.targets[i].p);
                            if (d < bd)
                            {
                                bd = d;
                                best = k;
                            }
                        }
                    }
                    if (best < 0)
                    {
                        break;
                    }
                    poiSurv[i] = best;
                    u[best].poi = i;
                    u[best].st = MOVE;
                    go(best, t, Vector(pl.targets[i].p.x, pl.targets[i].p.y, g.surveyAlt));
                    pl.assigns.push_back({t, 0, best, (int)i, pl.targets[i].p.x, pl.targets[i].p.y});
                    changed = true;
                }
                for (size_t i = 0; i < T; i++)
                {
                    if (poiDone[i] || poiSurv[i] < 0 || poiRelay[i] >= 0)
                    {
                        continue;
                    }
                    std::vector<Vector> C = connectedSet(false, poiSurv[i]);
                    const Vector& p = pl.targets[i].p;
                    Vector c = nearest(C, p);
                    double d = HDist(c, p);
                    Vector anchor = toward(c, p, std::min(d / 2.0, LINK), g.relayAlt);
                    int best = -1;
                    double bc = INF;
                    for (uint32_t k = 1; k <= N; k++)
                    {
                        if (!isSurv[k] && !u[k].dead && u[k].poi < 0)
                        {
                            double cost = HDist(cur[k], anchor) / g.speed;
                            if (cost < bc)
                            {
                                bc = cost;
                                best = k;
                            }
                        }
                    }
                    if (best < 0)
                    {
                        continue; // no relay free: this PoI's surveyor will ferry its report
                    }
                    poiRelay[i] = best;
                    u[best].poi = i;
                    u[best].st = MOVE;
                    go(best, t, anchor);
                    pl.assigns.push_back({t, 1, best, (int)i, anchor.x, anchor.y});
                    changed = true;
                }
            }
        }
        if (changed && t - lastTasks >= 1.0)
        {
            pl.events.push_back(PlanEvent{t, 2, -1, -1});
            lastTasks = t;
            changed = false;
        }
        pl.pos.push_back(cur);
    }
    return pl;
}

// --------------------------------------------------------------------------------------
// "monitor" plan: a fixed mesh for watching the comms under disturbances.
// GCS on the left, the surveyor 606 m east of it. Two relay lanes join them:
//   lane A (U1..U6): straight line, 7 hops  -> the minimum-hop route
//   lane B (U7..U13): an arc to the north, 8 hops -> one hop longer, away from lane A
// The surveyor sends a reliable POI_REPORT every reportEvery seconds. Disturbances
// (--jam*, --killUav/--killTime, --outage*, --ber with --berStart/--berEnd) are injected
// on top, and per-phase delivery is analysed by analyze_monitor.py.
// --------------------------------------------------------------------------------------
static Plan
BuildMonitorPlan()
{
    Plan pl;
    const uint32_t N = 14;
    g.nUav = N;
    const Vector gcs = GcsPos();
    pl.surveyor = N;
    pl.surveyors.push_back(N);
    std::vector<Vector> P(N + 1, gcs);
    // lane A: first hop 78 m (the climb from the 10 m mast to 60 m), then 88 m
    for (int i = 0; i < 6; i++)
    {
        P[1 + i] = Vector(gcs.x + 78 + 88 * i, gcs.y, g.relayAlt);
    }
    const Vector surv(gcs.x + 78 + 88 * 6, gcs.y, g.surveyAlt);
    P[N] = surv;
    // lane B: 7 relays on a circular arc over the same chord, 8 segments of about 86 m
    const double c = HDist(gcs, surv), want = 8 * 86.0;
    double lo = 1, hi = c;
    for (int it = 0; it < 80; it++)
    {
        double h = 0.5 * (lo + hi);
        double R = (c * c / 4 + h * h) / (2 * h);
        double th = 2 * std::asin(std::min(1.0, c / (2 * R)));
        double L = h > R ? R * (2 * M_PI - th) : R * th;
        (L < want ? lo : hi) = h;
    }
    double h = 0.5 * (lo + hi);
    double R = (c * c / 4 + h * h) / (2 * h);
    double th = 2 * std::asin(std::min(1.0, c / (2 * R)));
    Vector mid((gcs.x + surv.x) / 2, gcs.y, 0);
    Vector ctr(mid.x, gcs.y + h - R, 0); // circle centre below the chord
    double a0 = M_PI / 2 + th / 2;       // angle of the GCS end
    for (int i = 1; i <= 7; i++)
    {
        double a = a0 - th * i / 8.0;
        P[6 + i] = Vector(ctr.x + R * std::cos(a), ctr.y + R * std::sin(a), g.relayAlt);
    }
    // reports
    for (double t = 30; t < g.simTime - 15; t += g.reportEvery)
    {
        Target tg;
        tg.p = surv;
        tg.appear = t;
        tg.name = "R" + std::to_string(pl.targets.size() + 1);
        tg.reachedT = t;
        pl.events.push_back(PlanEvent{t, 0, (int)N, (int)pl.targets.size()});
        pl.targets.push_back(tg);
    }
    pl.events.push_back(PlanEvent{1.0, 2, -1, -1});
    uint32_t steps = (uint32_t)(g.simTime / pl.dt) + 1;
    for (uint32_t s = 0; s < steps; s++)
    {
        pl.pos.push_back(P);
    }
    return pl;
}

// --------------------------------------------------------------------------------------
// Trace replay (convert_run.py output)
// --------------------------------------------------------------------------------------
static bool
LoadTrace(Plan& pl)
{
    std::ifstream in(g.positions);
    if (!in)
    {
        NS_FATAL_ERROR("cannot open " << g.positions);
    }
    std::string line;
    std::getline(in, line); // t,node,x,y,z
    std::map<int, std::vector<std::pair<double, Vector>>> tr;
    double tmax = 0;
    while (std::getline(in, line))
    {
        std::stringstream ss(line);
        std::string a, b, c, d, e;
        if (!std::getline(ss, a, ',') || !std::getline(ss, b, ',') || !std::getline(ss, c, ',') ||
            !std::getline(ss, d, ',') || !std::getline(ss, e, ','))
        {
            continue;
        }
        double t = std::stod(a);
        int n = std::stoi(b);
        tr[n].emplace_back(t, Vector(std::stod(c), std::stod(d), std::stod(e)));
        tmax = std::max(tmax, t);
    }
    pl.dt = 0.5;
    uint32_t steps = (uint32_t)(std::min(tmax, g.simTime) / pl.dt) + 1;
    pl.pos.assign(steps, std::vector<Vector>(g.nUav + 1, GcsPos()));
    for (auto& kv : tr)
    {
        if (kv.first < 0 || kv.first > (int)g.nUav)
        {
            continue;
        }
        auto& v = kv.second;
        std::sort(v.begin(), v.end(), [](auto& x, auto& y) { return x.first < y.first; });
        size_t j = 0;
        for (uint32_t s = 0; s < steps; s++)
        {
            double t = s * pl.dt;
            while (j + 1 < v.size() && v[j + 1].first <= t)
            {
                j++;
            }
            pl.pos[s][kv.first] = v[j].second;
        }
    }
    if (!g.events.empty())
    {
        std::ifstream ev(g.events);
        std::getline(ev, line); // t,type,node,poi
        while (std::getline(ev, line))
        {
            std::stringstream ss(line);
            std::string a, b, c, d;
            std::getline(ss, a, ',');
            std::getline(ss, b, ',');
            std::getline(ss, c, ',');
            std::getline(ss, d, ',');
            if (b == "detect")
            {
                pl.events.push_back(PlanEvent{std::stod(a), 0, std::stoi(c), std::stoi(d)});
            }
            else if (b == "kill" && g.killUav < 0)
            {
                g.killUav = std::stoi(c);
                g.killTime = std::stod(a);
            }
        }
    }
    g.simTime = std::min(g.simTime, tmax);
    if (!g.pois.empty())
    {
        std::ifstream pf(g.pois);
        std::string pl2;
        std::getline(pf, pl2); // header
        while (std::getline(pf, pl2))
        {
            std::stringstream ss(pl2);
            std::string a, b, c, d, e;
            if (!std::getline(ss, a, ',') || !std::getline(ss, b, ',') || !std::getline(ss, c, ',') ||
                !std::getline(ss, d, ','))
            {
                continue;
            }
            std::getline(ss, e, ',');
            int i = std::stoi(a);
            if (i < 0 || i > 1000)
            {
                continue;
            }
            if ((int)pl.targets.size() <= i)
            {
                pl.targets.resize(i + 1);
            }
            pl.targets[i].p = Vector(std::stod(c), std::stod(d), g.surveyAlt);
            pl.targets[i].name = b;
            pl.targets[i].appear = e.empty() ? 0.0 : std::stod(e);
        }
    }
    return true;
}

// --------------------------------------------------------------------------------------
static void
MacTxDrop(Ptr<const Packet>)
{
    st.macTxDrop++;
}

static void
PhyRxDrop(Ptr<const Packet>, WifiPhyRxfailureReason)
{
    st.phyRxDropped++;
}

static double
Pct(std::vector<double> v, double q)
{
    if (v.empty())
    {
        return NAN;
    }
    std::sort(v.begin(), v.end());
    double i = q * (v.size() - 1);
    size_t lo = std::floor(i), hi = std::ceil(i);
    return v[lo] + (v[hi] - v[lo]) * (i - lo);
}

static std::string
F(double v, int p)
{
    if (std::isnan(v))
    {
        return "";
    }
    if (std::isinf(v))
    {
        return "inf";
    }
    std::ostringstream o;
    o << std::fixed << std::setprecision(p) << v;
    return o.str();
}

int
main(int argc, char* argv[])
{
    CommandLine cmd(__FILE__);
    cmd.AddValue("nUav", "Fleet size (built-in plan: last UAV surveys)", g.nUav);
    cmd.AddValue("simTime", "Simulated time [s]", g.simTime);
    cmd.AddValue("missionTime", "Mission time before recall [s]", g.missionTime);
    cmd.AddValue("seed", "Run number (PoI field + radio randomness)", g.seed);
    cmd.AddValue("dataMode", "802.11a rate, e.g. OfdmRate6Mbps, OfdmRate12Mbps", g.dataMode);
    cmd.AddValue("linkOracle", "Feed radio_net-style link up/down (100 m) to the routers (0/1)", g.linkOracle);
    cmd.AddValue("ber", "Bit error rate on every received frame", g.ber);
    cmd.AddValue("staleS", "Routing staleness [s]", g.staleS);
    cmd.AddValue("windowS", "Routing PDR window [s]", g.windowS);
    cmd.AddValue("killUav", "UAV number to kill (radio + airframe)", g.killUav);
    cmd.AddValue("killTime", "Kill time [s]", g.killTime);
    cmd.AddValue("plan", "Mission plan: chain (1 surveyor, relay chain per PoI) | assign (surveyors to PoIs first, then one relay per PoI)", g.plan);
    cmd.AddValue("poiWindow", "Seeded PoIs appear between 30 s and this time [s]", g.poiWindow);
    cmd.AddValue("nTargets", "Seeded PoIs besides T10 (gc1 plans)", g.nTargets);
    cmd.AddValue("atStart", "How many seeded PoIs exist at t=0", g.atStart);
    cmd.AddValue("speed", "UAV cruise speed [m/s]", g.speed);
    cmd.AddValue("surveyS", "Survey time per PoI [s]", g.surveyS);
    cmd.AddValue("rComm", "R_COMM: hard radio range [m] (organisers vary it)", g.maxRange);
    cmd.AddValue("gcsX", "GCS mast x [m]", g.gcsX);
    cmd.AddValue("gcsY", "GCS mast y [m]", g.gcsY);
    cmd.AddValue("metric", "Route metric: etx (team router) | hop (min-hop, as AODV/OLSR/DSDV)", g.metric);
    cmd.AddValue("reportEvery", "monitor plan: seconds between POI reports", g.reportEvery);
    cmd.AddValue("jamX", "Interference zone centre x [m]", g.jamX);
    cmd.AddValue("jamY", "Interference zone centre y [m]", g.jamY);
    cmd.AddValue("jamR", "Interference zone radius [m] (0 = off)", g.jamR);
    cmd.AddValue("jamStart", "Interference start [s]", g.jamStart);
    cmd.AddValue("jamEnd", "Interference end [s]", g.jamEnd);
    cmd.AddValue("jamBer", "Bit error rate inside the interference zone", g.jamBer);
    cmd.AddValue("berStart", "Apply --ber only from this time [s]", g.berStart);
    cmd.AddValue("berEnd", "... until this time [s]", g.berEnd);
    cmd.AddValue("animPackets", "NetAnim: animate every frame (0/1)", g.animPackets);
    cmd.AddValue("nSurveyors", "assign plan: how many of the UAVs are surveyors", g.nSurveyors);
    cmd.AddValue("assign", "Relay assignment: repo (relay_plan.py as coded) | fixed (farthest-from-GCS anchors first, as its docstring says)", g.assign);
    cmd.AddValue("killBeforePoi", "Kill the middle relay of PoI i's chain 1 s before it is detected", g.killBeforePoi);
    cmd.AddValue("outageUav", "UAV number with a radio outage", g.outageUav);
    cmd.AddValue("outageStart", "Outage start [s]", g.outageStart);
    cmd.AddValue("outageDur", "Outage duration [s]", g.outageDur);
    cmd.AddValue("szStatus", "STATUS JSON body size [B]", g.szStatus);
    cmd.AddValue("positions", "Trace replay: positions CSV from convert_run.py", g.positions);
    cmd.AddValue("pois", "Trace replay: PoI positions CSV (poi,name,x,y,appear) from convert_gazebo_ns3.py", g.pois);
    cmd.AddValue("events", "Trace replay: events CSV from convert_run.py", g.events);
    cmd.AddValue("outDir", "Output directory", g.outDir);
    cmd.AddValue("tag", "Label for this run", g.tag);
    cmd.AddValue("anim", "Write NetAnim XML (0/1)", g.anim);
    cmd.AddValue("viz", "Write <run>_viz.csv for the HTML playback viewer (0/1)", g.viz);
    cmd.Parse(argc, argv);

    RngSeedManager::SetSeed(2026);
    RngSeedManager::SetRun(g.seed);
    mkdir(g.outDir.c_str(), 0755);

    Plan pl;
    if (!g.positions.empty())
    {
        LoadTrace(pl);
    }
    else
    {
        pl = g.plan == "assign" ? BuildAssignPlan() : g.plan == "monitor" ? BuildMonitorPlan() : BuildPlan();
        if (g.plan == "assign" && g.killBeforePoi >= 0)
        {
            // kill the relay serving that PoI 1 s before the PoI is detected
            for (auto& e : pl.events)
            {
                if (e.type == 0 && e.poi == g.killBeforePoi)
                {
                    for (auto& a : pl.assigns)
                    {
                        if (a.kind == 1 && a.poi == e.poi && a.t <= e.t)
                        {
                            g.killUav = a.uav;
                        }
                    }
                    g.killTime = e.t - 1.0;
                }
            }
            if (g.killUav > 0)
            {
                pl = BuildAssignPlan();
            }
        }
        else if (g.killBeforePoi >= 0 && g.killBeforePoi < (int)pl.targets.size())
        {
            // first pass found when the PoI is detected; kill the middle relay just before
            for (auto& e : pl.events)
            {
                if (e.type == 0 && e.poi == g.killBeforePoi)
                {
                    // the relay holding the middle anchor of that chain at that moment
                    std::vector<Vector> pts = ChainPoints(GcsPos(), pl.targets[e.poi].p);
                    uint32_t step = std::min<size_t>((size_t)(e.t / pl.dt), pl.pos.size() - 1);
                    Vector mid = pts.empty() ? GcsPos() : pts[(pts.size() - 1) / 2];
                    double best = INF;
                    for (uint32_t k = 1; k < g.nUav; k++)
                    {
                        double d = CalculateDistance(pl.pos[step][k], mid);
                        if (d < best)
                        {
                            best = d;
                            g.killUav = k;
                        }
                    }
                    g.killTime = e.t - 1.0;
                }
            }
            pl = BuildPlan();
        }
    }
    const uint32_t N = g.nUav, nn = N + 1;

    std::ostringstream rid;
    if (!g.tag.empty())
    {
        rid << g.tag << "_";
    }
    rid << (g.positions.empty() ? "gc1" : "trace") << "_n" << N << "_s" << g.seed;
    if (g.killUav > 0)
    {
        rid << "_kill" << g.killUav;
    }
    if (g.ber > 0)
    {
        rid << "_ber" << g.ber;
    }
    if (!g.linkOracle)
    {
        rid << "_nooracle";
    }
    if (g.plan == "assign")
    {
        rid << "_" << g.plan << g.nSurveyors;
    }
    else if (g.plan != "chain")
    {
        rid << "_" << g.plan;
    }
    if (g.metric != "etx")
    {
        rid << "_" << g.metric;
    }
    if (g.jamR > 0)
    {
        rid << "_jam" << g.jamBer;
    }
    if (g.assign != "repo")
    {
        rid << "_" << g.assign;
    }
    if (g.outageUav > 0)
    {
        rid << "_outage" << g.outageUav;
    }

    // ---------------- radio (radio.yaml numbers) ----------------
    gNc.Create(nn);
    WifiHelper wifi;
    wifi.SetStandard(WIFI_STANDARD_80211a);
    wifi.SetRemoteStationManager("ns3::ConstantRateWifiManager", "DataMode", StringValue(g.dataMode),
                                 "ControlMode", StringValue("OfdmRate6Mbps"));
    YansWifiChannelHelper ch;
    ch.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    ch.AddPropagationLoss("ns3::LogDistancePropagationLossModel", "Exponent", DoubleValue(g.plExp),
                          "ReferenceDistance", DoubleValue(1.0), "ReferenceLoss", DoubleValue(g.pl0 + 10.0 * g.plExp * std::log10(100.0 / g.maxRange)) /* radio.yaml: budget calibrated at 100 m, scaled to R_COMM */);
    ch.AddPropagationLoss("ns3::RangePropagationLossModel", "MaxRange", DoubleValue(g.maxRange));
    YansWifiPhyHelper phy;
    phy.SetChannel(ch.Create());
    phy.Set("TxPowerStart", DoubleValue(g.txPowerDbm));
    phy.Set("TxPowerEnd", DoubleValue(g.txPowerDbm));
    // thermal noise over 20 MHz is -101 dBm; an 11 dB noise figure gives radio.yaml's -90 dBm floor
    phy.Set("RxNoiseFigure", DoubleValue(g.noiseFloorDbm + 101.0));
    WifiMacHelper mac;
    mac.SetType("ns3::AdhocWifiMac");
    NetDeviceContainer devs = wifi.Install(phy, mac, gNc);
    if (g.ber > 0 || g.jamR > 0)
    {
        for (uint32_t i = 0; i < devs.GetN(); i++)
        {
            Ptr<RateErrorModel> em = CreateObject<RateErrorModel>();
            em->SetUnit(RateErrorModel::ERROR_UNIT_BIT);
            em->SetRate(g.berStart < 0 ? g.ber : 0.0);
            DynamicCast<WifiNetDevice>(devs.Get(i))->GetPhy()->SetPostReceptionErrorModel(em);
            gEm.push_back(em);
        }
        if (g.jamR > 0 || g.berStart >= 0)
        {
            Simulator::Schedule(Seconds(0.0), &ErrorTick);
        }
    }

    // ---------------- mobility ----------------
    MobilityHelper mob;
    mob.SetMobilityModel("ns3::WaypointMobilityModel");
    mob.Install(gNc);
    for (uint32_t n = 0; n < nn; n++)
    {
        Ptr<WaypointMobilityModel> m = gNc.Get(n)->GetObject<WaypointMobilityModel>();
        for (uint32_t s = 0; s < pl.pos.size(); s++)
        {
            if (n == 0 && s > 0)
            {
                break;
            }
            m->AddWaypoint(Waypoint(Seconds(s * pl.dt), pl.pos[s][n]));
        }
    }

    // ---------------- IP only for one-hop addressing (no IP routing protocol) ----------------
    InternetStackHelper ip;
    ip.SetRoutingHelper(Ipv4StaticRoutingHelper());
    ip.Install(gNc);
    Ipv4AddressHelper addr;
    addr.SetBase("10.7.0.0", "255.255.0.0");
    gIfs = addr.Assign(devs);

    Config::ConnectWithoutContext("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/MacTxDrop", MakeCallback(&MacTxDrop));
    Config::ConnectWithoutContext("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/PhyRxDrop", MakeCallback(&PhyRxDrop));

    // ---------------- the stack ----------------
    gDead.assign(nn, false);
    gOutage.assign(nn, false);
    st.connSamples.assign(nn, 0);
    st.connTrue.assign(nn, 0);
    st.gcsHeard.resize(nn);
    Ptr<UniformRandomVariable> jit = CreateObject<UniformRandomVariable>();
    for (uint32_t n = 0; n < nn; n++)
    {
        StackNode* sn = new StackNode(n);
        gNodes.push_back(sn);
        sn->sock = Socket::CreateSocket(gNc.Get(n), UdpSocketFactory::GetTypeId());
        sn->sock->SetAllowBroadcast(true);
        sn->sock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 7000));
        sn->sock->SetRecvCallback(MakeCallback(&NodeRx));
        // ROS timers start whenever each node finishes booting: random phase per node
        double ph = jit->GetValue(0.0, 1.0);
        Simulator::Schedule(Seconds(ph * 0.2), &StackNode::Tick, sn);
        if (n == GCS)
        {
            Simulator::Schedule(Seconds(ph), &StackNode::Heartbeat, sn);
            Simulator::Schedule(Seconds(ph * 0.5), &StackNode::GcsRouteTick, sn);
        }
        else
        {
            Simulator::Schedule(Seconds(1.0 + ph), &StackNode::BroadcastStatus, sn);
            Simulator::Schedule(Seconds(ph * 0.5), &StackNode::RouteTick, sn);
        }
    }
    if (g.linkOracle)
    {
        Simulator::Schedule(Seconds(0.25), &LinkOracle);
    }
    if (getenv("UAVX_DEBUG"))
    {
        Simulator::Schedule(Seconds(atof(getenv("UAVX_DEBUG"))), &DebugDump);
    }

    for (auto& e : pl.events)
    {
        if (e.t > g.simTime)
        {
            continue;
        }
        if (e.type == 0 && e.uav > 0 && e.uav <= (int)N)
        {
            Simulator::Schedule(Seconds(e.t), &StackNode::Detect, gNodes[e.uav], e.poi);
        }
        else if (e.type == 1 && e.uav > 0)
        {
            Simulator::Schedule(Seconds(e.t), &StackNode::TaskDone, gNodes[e.uav], e.poi);
        }
        else if (e.type == 2 && e.t > 0)
        {
            for (uint32_t k = 1; k <= N; k++)
            {
                Simulator::Schedule(Seconds(e.t + 0.01 * k), &StackNode::SendTasks, gNodes[0], (int)k);
            }
        }
    }
    if (g.killUav > 0 && g.killTime >= 0)
    {
        Simulator::Schedule(Seconds(g.killTime), &Kill, (uint32_t)g.killUav);
    }
    if (g.outageUav > 0 && g.outageStart >= 0)
    {
        Simulator::Schedule(Seconds(g.outageStart), &OutageStart, (uint32_t)g.outageUav);
        Simulator::Schedule(Seconds(g.outageStart + g.outageDur), &OutageEnd, (uint32_t)g.outageUav);
    }

    if (g.viz)
    {
        gViz = new std::ofstream(g.outDir + "/" + rid.str() + "_viz.csv");
        *gViz << "# uavx-stack viz log, run " << rid.str() << "\n";
        *gViz << "meta,gcs,0,surveyor," << pl.surveyor << ",nuav," << N << ",range," << g.maxRange << ",simTime,"
              << g.simTime << ",missionTime," << g.missionTime << "\n";
        *gViz << "meta2,metric," << g.metric << ",plan," << g.plan << ",seed," << g.seed << "\n";
        if (g.jamR > 0)
        {
            *gViz << "dist,jam," << g.jamStart << "," << g.jamEnd << "," << g.jamX << "," << g.jamY << "," << g.jamR << ","
                  << g.jamBer << "\n";
        }
        if (g.ber > 0)
        {
            *gViz << "dist,ber," << (g.berStart < 0 ? 0.0 : g.berStart) << "," << (g.berStart < 0 ? g.simTime : g.berEnd)
                  << "," << g.ber << "\n";
        }
        if (g.killUav > 0 && g.killTime >= 0)
        {
            *gViz << "dist,kill," << g.killTime << "," << g.killUav << "\n";
        }
        if (g.outageUav > 0 && g.outageStart >= 0)
        {
            *gViz << "dist,outage," << g.outageStart << "," << g.outageStart + g.outageDur << "," << g.outageUav << "\n";
        }
        *gViz << "surveyors";
        if (pl.surveyors.empty())
        {
            *gViz << "," << pl.surveyor;
        }
        for (int k : pl.surveyors)
        {
            *gViz << "," << k;
        }
        *gViz << "\n";
        for (auto& a : pl.assigns)
        {
            *gViz << "assign," << F(a.t, 2) << "," << a.kind << "," << a.uav << "," << a.poi << "," << F(a.x, 1) << ","
                  << F(a.y, 1) << "\n";
        }
        for (size_t i = 0; i < pl.targets.size(); i++)
        {
            auto& tg = pl.targets[i];
            *gViz << "target," << i << "," << tg.name << "," << F(tg.p.x, 1) << "," << F(tg.p.y, 1) << ","
                  << F(tg.appear, 1) << "," << tg.skipped << "," << tg.relaysNeeded << "\n";
        }
        Simulator::Schedule(Seconds(0.0), &VizTick);
    }

    AnimationInterface* anim = nullptr;
    if (g.anim)
    {
        // extra display-only nodes (no radio): PoI markers and the interference zone
        gAnimTargets = pl.targets;
        gAnimSurv.assign(nn, false);
        for (int k : pl.surveyors)
        {
            gAnimSurv[k] = true;
        }
        gAnimSurv[pl.surveyor] = true;
        if (g.plan != "monitor")
        {
            for (auto& tg : pl.targets)
            {
                Ptr<Node> m = CreateObject<Node>();
                Ptr<ConstantPositionMobilityModel> mm = CreateObject<ConstantPositionMobilityModel>();
                mm->SetPosition(Vector(tg.p.x, tg.p.y, 0));
                m->AggregateObject(mm);
                gAnimPoiNodes.push_back(m->GetId());
            }
        }
        if (g.jamR > 0)
        {
            Ptr<Node> m = CreateObject<Node>();
            Ptr<ConstantPositionMobilityModel> mm = CreateObject<ConstantPositionMobilityModel>();
            mm->SetPosition(Vector(g.jamX, g.jamY - 30, 0));
            m->AggregateObject(mm);
            gAnimJamNode = m->GetId();
        }
        anim = new AnimationInterface(g.outDir + "/" + rid.str() + "_anim.xml");
        gAnim = anim;
        if (!g.animPackets)
        {
            anim->SkipPacketTracing();
        }
        else
        {
            anim->SetMaxPktsPerTraceFile(50000000);
        }
        anim->SetMobilityPollInterval(Seconds(1));
        // fill NetAnim's Packets and Stats tabs: per-packet header details, Wi-Fi MAC/PHY counters, IP/MAC and route tables
        anim->EnablePacketMetadata(true);
        anim->EnableWifiMacCounters(Seconds(0), Seconds(g.simTime), Seconds(1));
        anim->EnableWifiPhyCounters(Seconds(0), Seconds(g.simTime), Seconds(1));
        anim->EnableIpv4L3ProtocolCounters(Seconds(0), Seconds(g.simTime), Seconds(1));
        gRoutesXml.open(g.outDir + "/" + rid.str() + "_routes.xml");
        gRoutesXml << "<anim ver=\"netanim-3.109\" filetype=\"routing\" >\n";
        gCtrOutbox = anim->AddNodeCounter("Outbox (frames waiting)", AnimationInterface::UINT32_COUNTER);
        gCtrFwd = anim->AddNodeCounter("Frames forwarded", AnimationInterface::UINT32_COUNTER);
        gCtrHops = anim->AddNodeCounter("Hops to GCS", AnimationInterface::UINT32_COUNTER);
        gCtrCost = anim->AddNodeCounter("Route cost to GCS", AnimationInterface::DOUBLE_COUNTER);
        Simulator::Schedule(Seconds(0.0), &AnimTick);
    }

    Simulator::Stop(Seconds(g.simTime));
    Simulator::Run();
    if (gRoutesXml.is_open())
    {
        gRoutesXml << "</anim>\n";
        gRoutesXml.close();
    }
    if (gViz)
    {
        gViz->close();
    }

    // ---------------- results ----------------
    std::ofstream rep(g.outDir + "/" + rid.str() + "_reports.csv");
    rep << "poi,name,x,y,relays_needed,uav,detect_s,connected_at_detect,route_hops_at_detect,report_latency_s,"
           "report_hops,attempts,ack_rtt_s,status\n";
    std::vector<double> lat;
    uint32_t det = 0, deliv = 0, in10 = 0;
    for (size_t i = 0; i < pl.targets.size() || (g.positions.size() && i < st.reports.size()); i++)
    {
        int poi = i;
        auto it = st.reports.find(poi);
        std::string status = "not_reached";
        ReportStat r;
        if (it != st.reports.end())
        {
            r = it->second;
        }
        if (i < pl.targets.size() && pl.targets[i].skipped)
        {
            status = "too_far_for_fleet";
        }
        double l = NAN;
        if (r.detectT >= 0)
        {
            det++;
            status = "lost";
            if (r.firstRx >= 0)
            {
                l = r.firstRx - r.detectT;
                lat.push_back(l);
                deliv++;
                in10 += l <= 10 ? 1 : 0;
                status = l <= 10 ? "ok" : "late";
            }
        }
        rep << poi << "," << (i < pl.targets.size() ? pl.targets[i].name : "") << ","
            << (i < pl.targets.size() ? F(pl.targets[i].p.x, 1) : "") << ","
            << (i < pl.targets.size() ? F(pl.targets[i].p.y, 1) : "") << ","
            << (i < pl.targets.size() ? std::to_string(pl.targets[i].relaysNeeded) : "") << ","
            << (r.uav >= 0 ? std::to_string(r.uav) : "") << "," << (r.detectT >= 0 ? F(r.detectT, 2) : "") << ","
            << r.connectedAtDetect << "," << (r.detectT >= 0 ? std::to_string((int)r.routeHopsAtDetect) : "") << ","
            << F(l) << "," << (r.hops >= 0 ? std::to_string(r.hops + 1) : "") << "," << r.attempts << ","
            << (r.ackT >= 0 ? F(r.ackT - r.detectT) : "") << "," << status << "\n";
    }

    // e2e by kind and by hop count
    std::ofstream e2(g.outDir + "/" + rid.str() + "_e2e.csv");
    e2 << "kind,src,dst,hops,latency_s,attempt\n";
    std::map<int, std::vector<double>> byHops;
    for (auto& e : st.e2e)
    {
        e2 << KindName(e.kind) << "," << e.src << "," << e.dst << "," << e.hops + 1 << "," << F(e.latency, 5) << ","
           << (int)e.attempt << "\n";
        if (e.attempt == 1)
        {
            byHops[e.hops + 1].push_back(e.latency);
        }
    }

    double connAll = 0, connN = 0;
    std::ostringstream connPer;
    for (uint32_t k = 1; k <= N; k++)
    {
        if (st.connSamples[k] > 0)
        {
            connAll += st.connTrue[k];
            connN += st.connSamples[k];
        }
    }
    uint64_t routeChanges = 0, maxFwd = 0;
    for (uint32_t k = 1; k <= N; k++)
    {
        routeChanges += gNodes[k]->route.changes;
        maxFwd = std::max<uint64_t>(maxFwd, gNodes[k]->forwarded);
    }
    uint64_t txBytes = 0, ctrlBytes = 0;
    for (auto& kv : st.txBytesByKind)
    {
        txBytes += kv.second;
        if (kv.first == "STATUS" || kv.first == "HEARTBEAT")
        {
            ctrlBytes += kv.second;
        }
    }

    // recovery after a kill: for every live UAV, first frame the GCS hears from it after the kill
    double recovery = NAN;
    if (g.killUav > 0 && g.killTime >= 0)
    {
        recovery = 0;
        for (uint32_t k = 1; k <= N; k++)
        {
            if ((int)k == g.killUav)
            {
                continue;
            }
            double last = -1, first = -1;
            for (double t : st.gcsHeard[k])
            {
                if (t <= g.killTime)
                {
                    last = t;
                }
                else if (first < 0)
                {
                    first = t;
                }
            }
            if (last >= g.killTime - 3 && first > 0)
            {
                recovery = std::max(recovery, first - g.killTime);
            }
        }
    }

    std::string sp = g.outDir + "/summary.csv";
    struct stat sb;
    bool nf = stat(sp.c_str(), &sb) != 0;
    std::ofstream sum(sp, std::ios::app);
    if (nf)
    {
        sum << "run,tag,mode,n_uav,seed,link_oracle,ber,kill_uav,kill_time,targets,too_far_for_fleet,detected,"
               "delivered,within_10s,report_lat_median_s,report_lat_p95_s,report_lat_max_s,reliable_sent,"
               "reliable_acked,ack_rtt_median_s,ustatus_pdr,uav_route_up_frac,route_changes,retx,forwarded,"
               "max_forwarded_by_one_uav,undeliverable,ttl_dropped,mac_tx_drops,phy_rx_drops,control_bytes_frac,"
               "lat_1hop_ms,lat_7hop_ms,lat_13hop_ms,lat_14hop_ms,recovery_s\n";
    }
    uint32_t tooFar = 0;
    for (auto& t : pl.targets)
    {
        tooFar += t.skipped;
    }
    auto hopMs = [&](int h) { return byHops.count(h) ? F(1000 * Pct(byHops[h], 0.5), 2) : std::string(""); };
    sum << rid.str() << "," << g.tag << "," << (g.positions.empty() ? "gc1" : "trace") << "," << N << "," << g.seed
        << "," << g.linkOracle << "," << g.ber << "," << g.killUav << "," << g.killTime << "," << pl.targets.size()
        << "," << tooFar << "," << det << "," << deliv << "," << in10 << "," << F(Pct(lat, 0.5)) << ","
        << F(Pct(lat, 0.95)) << "," << F(Pct(lat, 1.0)) << "," << st.reliableSent << "," << st.reliableAcked << ","
        << F(Pct(st.ackLatency, 0.5)) << "," << F(st.ustatusTx ? double(st.ustatusRx) / st.ustatusTx : NAN, 4)
        << "," << F(connN ? connAll / connN : NAN, 4) << "," << routeChanges << "," << st.retx << ","
        << st.forwarded << "," << maxFwd << "," << st.undeliverable << "," << st.ttlDropped << "," << st.macTxDrop
        << "," << st.phyRxDropped << "," << F(txBytes ? double(ctrlBytes) / txBytes : NAN, 4) << "," << hopMs(1)
        << "," << hopMs(7) << "," << hopMs(13) << "," << hopMs(14) << "," << F(recovery, 2) << "\n";

    std::cout << "Run " << rid.str() << ": PoIs detected " << det << "/"
              << std::max(pl.targets.size(), st.reports.size()) << " (" << tooFar
              << " beyond the fleet's relay reach), reports delivered " << deliv << ", within 10 s " << in10
              << ", latency median " << F(Pct(lat, 0.5), 3) << " s / max " << F(Pct(lat, 1.0), 3)
              << " s, unicast STATUS PDR " << F(st.ustatusTx ? double(st.ustatusRx) / st.ustatusTx : NAN, 3)
              << ", UAV route-up time " << F(connN ? connAll / connN : NAN, 3) << ", route changes " << routeChanges
              << (g.killUav > 0 ? ", recovery " + F(recovery, 2) + " s" : "") << std::endl;

    // positions for plotting
    std::ofstream pos(g.outDir + "/" + rid.str() + "_positions.csv");
    pos << "t,node,x,y,z\n";
    for (uint32_t s = 0; s < pl.pos.size(); s += 2)
    {
        for (uint32_t n = 0; n < nn; n++)
        {
            const Vector& p = pl.pos[s][n];
            pos << F(s * pl.dt, 1) << "," << n << "," << F(p.x, 1) << "," << F(p.y, 1) << "," << F(p.z, 1) << "\n";
        }
    }
    delete anim;
    Simulator::Destroy();
    return 0;
}
