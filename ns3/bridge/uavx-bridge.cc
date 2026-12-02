/*
 * uavx-bridge: ns-3 as the radio channel of the UAV-X Gazebo SITL stack.
 *
 * The team's radio_net node (ros2/src/uavx_swarm/uavx_swarm/nodes/radio_net.py) asks a channel
 * backend for the quality of every link every update_interval_s, using Gazebo ground-truth
 * positions. radio_backend.py's Ns3Backend sends those questions here over a local TCP socket
 * and this program answers with ns-3's own models:
 *
 *   path loss      ns3::LogDistancePropagationLossModel (radio.yaml exponent and reference loss)
 *                  + ns3::RangePropagationLossModel: no link beyond R_COMM (Q13, hard)
 *   frame success  ns3::NistErrorRateModel for the 802.11a OFDM 6 Mbit/s mode over frame_bits
 *   delay          ns3 WifiPhy airtime of the frame at 6 Mbit/s + expected retries
 *
 * radio_net keeps doing the smoothing, up/down hysteresis, per-frame draw, impairments and
 * logging, exactly as with its internal backend.
 *
 * Protocol (one request per line, one answer per line):
 *   P tx_dbm uav_gain gcs_gain pl0 exp noise_dbm r_comm ref_range frame_bits   -> OK
 *   E t a ax ay az b bx by bz gcs_link extra_db                               -> pdr snr_db latency_ms dist_m
 *   Q                                                                          -> BYE (closes)
 * Every position it is given is also written to <log>_positions.csv (t,node,x,y,z), so the same
 * Gazebo run can be replayed packet by packet with uavx-stack --positions and shown in NetAnim.
 *
 *   ./ns3 run "uavx-bridge --port=5577 --log=/mnt/d/uavx-ns3/bridge-logs/run1"
 */
#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/propagation-module.h"
#include "ns3/wifi-module.h"

#include <arpa/inet.h>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

using namespace ns3;

struct Params
{
    double tx = 12.6, uavGain = 0, gcsGain = 0, pl0 = 40, exp = 2.6, noise = -90, rComm = 100, refRange = 100,
           frameBits = 2048;
};

class UavxChannel
{
  public:
    Params p;
    Ptr<LogDistancePropagationLossModel> logd;
    Ptr<NistErrorRateModel> err;
    Ptr<ConstantPositionMobilityModel> ma, mb;
    WifiMode mode;
    WifiTxVector txv;
    double airtimeMs = 0;

    UavxChannel()
    {
        logd = CreateObject<LogDistancePropagationLossModel>();
        err = CreateObject<NistErrorRateModel>();
        ma = CreateObject<ConstantPositionMobilityModel>();
        mb = CreateObject<ConstantPositionMobilityModel>();
        SetMode("OfdmRate6Mbps");
    }

    void SetMode(const std::string& name)
    {
        mode = WifiMode(name);
        txv = WifiTxVector(mode, 0, WIFI_PREAMBLE_LONG, NanoSeconds(800), 1, 1, 0, 20, false);
        Apply();
    }

    void Apply()
    {
        logd->SetAttribute("Exponent", DoubleValue(p.exp));
        logd->SetAttribute("ReferenceDistance", DoubleValue(1.0));
        logd->SetAttribute("ReferenceLoss", DoubleValue(p.pl0));
        Time d = WifiPhy::CalculateTxDuration(uint32_t(p.frameBits / 8), txv, WIFI_PHY_BAND_5GHZ);
        airtimeMs = d.GetSeconds() * 1000.0;
    }

    // returns pdr, snr_db, latency_ms, distance_m
    void Eval(const Vector& a, const Vector& b, bool gcsLink, double extraDb, double out[4])
    {
        double d = CalculateDistance(a, b);
        // radio.yaml calibrates the link budget at reference_range_m and scales distance by
        // reference_range / R_COMM, so a healthy link has the same margin at R_COMM whatever it is
        double scale = (p.rComm > 0 && p.refRange > 0) ? p.refRange / p.rComm : 1.0;
        ma->SetPosition(Vector(0, 0, 0));
        mb->SetPosition(Vector(std::max(1.0, d * scale), 0, 0));
        double gains = p.uavGain + (gcsLink ? p.gcsGain : p.uavGain);
        double rx = logd->CalcRxPower(p.tx + gains, ma, mb) - extraDb;
        double snrDb = rx - p.noise;
        double pdr = 0;
        if (d <= p.rComm) // the organisers' hard range: no tail beyond R_COMM
        {
            double snr = std::pow(10.0, snrDb / 10.0);
            pdr = err->GetChunkSuccessRate(mode, txv, snr, uint64_t(p.frameBits), 1, WIFI_PPDU_FIELD_DATA, SU_STA_ID);
            pdr = std::min(1.0, std::max(0.0, pdr));
        }
        // airtime plus the expected retransmissions (802.11 MAC retry, ~0.1 ms backoff each)
        double tries = 1.0 / std::max(pdr, 0.05);
        out[0] = pdr;
        out[1] = snrDb;
        out[2] = tries * (airtimeMs + 0.1);
        out[3] = d;
    }
};

int
main(int argc, char* argv[])
{
    int port = 5577;
    std::string log = "";
    std::string dataMode = "OfdmRate6Mbps";
    CommandLine cmd(__FILE__);
    cmd.AddValue("port", "TCP port on 127.0.0.1", port);
    cmd.AddValue("log", "Prefix for <log>_positions.csv, <log>_links.csv and <log>_live.json (empty = none)", log);
    cmd.AddValue("dataMode", "802.11a rate whose error curve is used: OfdmRate6Mbps .. OfdmRate54Mbps", dataMode);
    cmd.Parse(argc, argv);

    UavxChannel ch;
    ch.SetMode(dataMode);
    std::ofstream posLog, linkLog;
    if (!log.empty())
    {
        posLog.open(log + "_positions.csv");
        posLog << "t,node,x,y,z\n";
        linkLog.open(log + "_links.csv");
        linkLog << "t,a,b,dist_m,snr_db,pdr,delivered,disturbance\n";
    }

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(srv, (sockaddr*)&addr, sizeof(addr)) < 0 || listen(srv, 4) < 0)
    {
        perror("uavx-bridge: bind/listen");
        return 1;
    }
    std::printf("uavx-bridge: ns-3 %s channel ready on 127.0.0.1:%d (802.11a %s, NIST error model)\n",
                "LogDistance+Range", port, dataMode.c_str());
    std::fflush(stdout);

    std::map<std::string, double> lastLogged; // node -> last t written to the positions log
    // live state for the UAV-X Lab live page: <log>_live.json, rewritten every 0.5 s of sim time
    std::map<std::string, Vector> livePos;
    std::map<std::pair<std::string, std::string>, std::array<double, 4>> liveLink; // pdr, snr, dist, delivered
    std::map<std::pair<std::string, std::string>, std::string> liveLabel;          // disturbance on the link
    std::string liveDist = "{}"; // disturbances in force, as sent by radio_net (JSON)
    std::ofstream distLog;
    if (!log.empty())
    {
        distLog.open(log + "_disturbances.jsonl");
    }
    double lastLive = -1;
    uint64_t totalQueries = 0;
    auto writeLive = [&](double t) {
        if (log.empty())
        {
            return;
        }
        std::ofstream f(log + "_live.tmp");
        f << "{\"t\":" << t << ",\"queries\":" << totalQueries << ",\"model\":\"ns-3 LogDistance+Range, NIST "
          << dataMode << "\",\"r_comm\":" << ch.p.rComm << ",\"nodes\":{";
        bool first = true;
        for (auto& kv : livePos)
        {
            f << (first ? "" : ",") << "\"" << kv.first << "\":[" << kv.second.x << "," << kv.second.y << ","
              << kv.second.z << "]";
            first = false;
        }
        f << "},\"links\":[";
        first = true;
        for (auto& kv : liveLink)
        {
            const std::string& lb = liveLabel[kv.first];
            f << (first ? "" : ",") << "[\"" << kv.first.first << "\",\"" << kv.first.second << "\"," << kv.second[0]
              << "," << kv.second[1] << "," << kv.second[2] << "," << kv.second[3] << ",\"" << lb << "\"]";
            first = false;
        }
        f << "],\"disturbances\":" << liveDist << "}\n";
        f.close();
        std::rename((log + "_live.tmp").c_str(), (log + "_live.json").c_str());
    };
    for (;;)
    {
        int c = accept(srv, nullptr, nullptr);
        if (c < 0)
        {
            continue;
        }
        setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        std::printf("uavx-bridge: radio_net connected\n");
        std::fflush(stdout);
        std::string buf;
        char tmp[65536];
        bool open = true;
        uint64_t queries = 0;
        while (open)
        {
            ssize_t n = recv(c, tmp, sizeof(tmp), 0);
            if (n <= 0)
            {
                break;
            }
            buf.append(tmp, n);
            std::string out;
            size_t nl;
            while ((nl = buf.find('\n')) != std::string::npos)
            {
                std::string line = buf.substr(0, nl);
                buf.erase(0, nl + 1);
                std::istringstream in(line);
                std::string op;
                in >> op;
                if (op == "P")
                {
                    Params& p = ch.p;
                    in >> p.tx >> p.uavGain >> p.gcsGain >> p.pl0 >> p.exp >> p.noise >> p.rComm >> p.refRange >>
                        p.frameBits;
                    ch.Apply();
                    out += "OK\n";
                    std::printf("uavx-bridge: params tx %.1f dBm, PL0 %.1f dB, n %.2f, noise %.1f dBm, R_COMM %.0f m, "
                                "frame %.0f bits, airtime %.3f ms\n",
                                p.tx, p.pl0, p.exp, p.noise, p.rComm, p.frameBits, ch.airtimeMs);
                    std::fflush(stdout);
                }
                else if (op == "E")
                {
                    double t, ax, ay, az, bx, by, bz, extra;
                    int gl;
                    std::string a, b;
                    in >> t >> a >> ax >> ay >> az >> b >> bx >> by >> bz >> gl >> extra;
                    // optional: frame survival from the console disturbances (outage, packet loss, BER) and their label
                    double survive = 1.0;
                    std::string label;
                    if (!(in >> survive))
                    {
                        survive = 1.0;
                    }
                    in >> label;
                    if (label == "-")
                    {
                        label.clear();
                    }
                    double r[4];
                    ch.Eval(Vector(ax, ay, az), Vector(bx, by, bz), gl != 0, extra, r);
                    char o[160];
                    std::snprintf(o, sizeof(o), "%.6f %.3f %.3f %.2f\n", r[0], r[1], r[2], r[3]);
                    out += o;
                    queries++;
                    totalQueries++;
                    livePos[a] = Vector(ax, ay, az);
                    livePos[b] = Vector(bx, by, bz);
                    liveLink[{a, b}] = {r[0], r[1], r[3], r[0] * survive};
                    liveLabel[{a, b}] = label;
                    if (t - lastLive >= 0.5)
                    {
                        lastLive = t;
                        writeLive(t);
                        if (posLog.is_open())
                        {
                            posLog.flush(); // the run may be stopped at any moment: keep the logs whole
                            linkLog.flush();
                        }
                    }
                    if (posLog.is_open())
                    {
                        for (auto& nv : {std::make_pair(a, Vector(ax, ay, az)), std::make_pair(b, Vector(bx, by, bz))})
                        {
                            auto it = lastLogged.find(nv.first);
                            if (it == lastLogged.end() || t - it->second >= 0.49)
                            {
                                lastLogged[nv.first] = t;
                                posLog << t << "," << nv.first << "," << nv.second.x << "," << nv.second.y << ","
                                       << nv.second.z << "\n";
                            }
                        }
                        linkLog << t << "," << a << "," << b << "," << r[3] << "," << r[1] << "," << r[0] << ","
                                << r[0] * survive << "," << label << "\n";
                    }
                }
                else if (op == "D")
                {
                    // D <t> <json>: disturbances in force (from the Gazebo control panel / scenario)
                    double t = 0;
                    in >> t;
                    std::string js;
                    std::getline(in, js);
                    size_t k = js.find_first_not_of(' ');
                    liveDist = (k == std::string::npos) ? "{}" : js.substr(k);
                    if (distLog.is_open())
                    {
                        distLog << "{\"t\":" << t << ",\"state\":" << liveDist << "}\n";
                        distLog.flush();
                    }
                    std::printf("uavx-bridge: t=%.1f disturbances %s\n", t, liveDist.c_str());
                    std::fflush(stdout);
                    out += "OK\n";
                }
                else if (op == "Q")
                {
                    out += "BYE\n";
                    open = false;
                    break;
                }
                else if (!op.empty())
                {
                    out += "ERR\n";
                }
            }
            if (!out.empty())
            {
                send(c, out.data(), out.size(), 0);
            }
        }
        close(c);
        if (posLog.is_open())
        {
            posLog.flush();
            linkLog.flush();
        }
        std::printf("uavx-bridge: radio_net disconnected after %llu link queries\n", (unsigned long long)queries);
        std::fflush(stdout);
    }
    return 0;
}
