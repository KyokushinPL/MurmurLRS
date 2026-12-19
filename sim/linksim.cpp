// MurmurLRS / ExpressLRS link simulator.
//
// Runs a TX endpoint and an RX endpoint (each a shared library built from the
// real OTA, encryption and session code, see endpoint.cpp) slot by slot over a
// simulated radio channel, and reports what reaches the flight controller.
//
//   linksim --preset v12-xr4-900 --scenario blackout --firmware both
//   linksim --family LR1121 --rate RATE_LORA_DUAL_150HZ --setup xband --scenario rxreboot
//   linksim --list
#include "endpoint_api.h"
#include "sim_tables.h"
#include <dlfcn.h>
#include <unistd.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

namespace {

struct Preset {
    const char *name, *description, *tx_family, *rx_family, *rate;
    double mhz;
    int channels;          // FHSS channels: FCC915 40, ISM2400 80
    double tx_dbm, rx_dbm; // TX module power, receiver telemetry power
    int switch_mode;       // OtaSwitchMode_e
};

// Target hardware: HelloRadio V12 Max (internal LR1121, up to 1 W), RadioMaster XR4
// (two LR1121, 100 mW telemetry), and 2.4 GHz whoops with onboard ELRS (SX128x family).
const Preset presets[] = {
    {"v12-xr4-900", "V12 Max (LR1121) -> XR4 (LR1121), 900 MHz 200Hz Full", "LR1121", "LR1121",
     "RATE_LORA_900_200HZ_8CH", 915, 40, 30, 20, 2},
    {"v12-xr4-2g4", "V12 Max (LR1121) -> XR4 (LR1121), 2.4 GHz 333Hz Full", "LR1121", "LR1121",
     "RATE_LORA_2G4_333HZ_8CH", 2440, 80, 30, 20, 2},
    {"v12-whoop-2g4", "V12 Max (LR1121) -> onboard whoop RX (SX128x), 2.4 GHz 333Hz Full", "LR1121", "SX128X",
     "RATE_LORA_2G4_333HZ_8CH", 2440, 80, 24, 17, 2},
    {"v12-xr4-900-250", "V12 Max (LR1121) -> XR4 (LR1121), 900 MHz 250Hz (8-byte packets)", "LR1121", "LR1121",
     "RATE_LORA_900_250HZ", 915, 40, 30, 20, 0},
};

// Antenna and radio arrangements. "switch": single-radio RX with two antennas that
// switches after a missed packet. "true": dual-radio TX and RX in diversity mode, both
// radios listen on one frequency and each side transmits on one radio. "gemini": both
// sides send on two frequencies at once. "xband": Gemini Xband, 900 MHz + 2.4 GHz.
struct Setup { const char *name, *description; int rx_branches, tx_branches, gemini; bool rx_switch; };
const Setup setups[] = {
    {"single", "single antenna", 1, 1, 0, false},
    {"switch", "RX antenna diversity (switching)", 2, 1, 0, true},
    {"true", "true diversity (dual-radio TX and RX)", 2, 2, 0, false},
    {"gemini", "Gemini (dual-radio, two frequencies)", 2, 2, 1, false},
    {"xband", "Gemini Xband (900 MHz + 2.4 GHz)", 2, 2, 2, false},
};

struct Options {
    std::string preset = "v12-xr4-900", scenario = "blackout", firmware = "both", csv;
    std::string setup = "single", family, rate, lib_dir, tx_family, rx_family;
    double duration = 0, start = 10, length = 8, max_km = 0, env_loss = 25, gain = 2;
    double shadow_db = 4, shadow_tau = 2, fast_db = 2, dl_loss = 0.5, ul_loss = 0.02;
    double tx_dbm = NAN, rx_dbm = NAN;
    int tlm = 0;           // expresslrs_tlm_ratio_e, 0 = Std
    unsigned seed = 1;
    bool json = false;
};

struct Endpoint {
    const EpApi *api = nullptr;
};

std::string exe_dir()
{
    char buf[4096];
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return ".";
    buf[n] = 0;
    std::string s(buf);
    return s.substr(0, s.rfind('/'));
}

Endpoint load(const std::string &dir, const std::string &file)
{
    const std::string path = (dir.empty() ? exe_dir() : dir) + "/" + file;
    void *h = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!h) { fprintf(stderr, "dlopen %s: %s\n", path.c_str(), dlerror()); exit(2); }
    auto get = reinterpret_cast<EpGetApi>(dlsym(h, "ep_get_api"));
    if (!get) { fprintf(stderr, "%s has no ep_get_api\n", path.c_str()); exit(2); }
    return Endpoint{get()};
}

const SimRate *find_rate(const char *family, const char *rate)
{
    for (unsigned i = 0; i < sim_rate_count; ++i)
        if (!strcmp(sim_rates[i].family, family) && !strcmp(sim_rates[i].rate, rate)) return &sim_rates[i];
    fprintf(stderr, "rate %s not in the %s table\n", rate, family);
    exit(2);
}

double fspl(double km, double mhz) { return 20 * log10(std::max(km, 0.001)) + 20 * log10(mhz) + 32.44; }

struct Result {
    std::string firmware;
    uint32_t rc_frames = 0, expected = 0, gaps_over_500 = 0, failsafes = 0, key_drops = 0, sessions = 0;
    uint32_t channel_errors = 0;
    double longest_gap_ms = 0, no_control_s = 0, recovery_s = -1, loss_km = -1, first_rc_s = -1;
    double up_ok = 0, down_ok = 0, tlm_accepted = 0;
};

class Sim {
public:
    Sim(const Options &o, const Preset &p, const Setup &su, bool murmur)
        : o_(o), p_(p), su_(su), murmur_(murmur), rng_(o.seed)
    {
        up_ = find_rate(p.tx_family, p.rate);
        rx_rate_ = find_rate(p.rx_family, p.rate);
        const std::string dir = murmur ? o.lib_dir : "";
        tx_ = load(dir, murmur ? "ep_tx_murmur.so" : "ep_tx_stock.so");
        rx_ = load(dir, murmur ? "ep_rx_murmur.so" : "ep_rx_stock.so");
        mhz_b_ = su.gemini == 2 ? 2440 : p.mhz;
        tx_dbm_ = std::isnan(o.tx_dbm) ? p.tx_dbm : o.tx_dbm;
        rx_dbm_ = std::isnan(o.rx_dbm) ? p.rx_dbm : o.rx_dbm;
        for (int i = 0; i < 2; ++i) {
            EpConfig c = {};
            const SimRate *r = i == 0 ? up_ : rx_rate_;
            c.is_tx = i == 0;
            c.interval_us = r->interval_us;
            c.hop_interval = r->hop_interval;
            c.packet_size = r->packet_size;
            c.tlm_default = r->tlm_default;
            c.tlm_configured = o.tlm;
            c.rate_enum = r->enum_rate;
            c.fhss_channels = p.channels;
            c.switch_mode = p.switch_mode;
            c.disconnect_ms = r->disconnect_ms;
            c.rx_lock_ms = r->rx_lock_ms;
            c.sync_disconnected_ms = r->sync_disconnected_ms;
            c.sync_connected_ms = r->sync_connected_ms;
            c.gemini = su.gemini;
            const uint8_t uid[6] = {0x4d, 0x75, 0x72, 0x6d, 0x75, 0x72};
            memcpy(c.uid, uid, 6);
            c.seed = (uint64_t)o.seed * 1000003ULL + i * 7919ULL + (murmur ? 17 : 0);
            (i == 0 ? tx_ : rx_).api->init(&c);
        }
    }

    // Uplink budget at which half the packets arrive, in km of free space plus env loss.
    double uplink_limit_km() const
    {
        const double budget = tx_dbm_ + 2 * o_.gain - rx_rate_->sensitivity_dbm - o_.env_loss;
        return pow(10, (budget - 20 * log10(p_.mhz) - 32.44) / 20);
    }
    double downlink_limit_km() const
    {
        const double budget = rx_dbm_ + 2 * o_.gain - up_->sensitivity_dbm - o_.env_loss;
        return pow(10, (budget - 20 * log10(p_.mhz) - 32.44) / 20);
    }

    Result run(FILE *csv)
    {
        Result res;
        res.firmware = murmur_ ? "murmurlrs" : "stock";
        const std::string &sc = o_.scenario;
        double duration = o_.duration;
        if (duration <= 0) {
            if (sc == "blackout" || sc == "full-blackout" || sc == "forged-idle") duration = o_.start + o_.length + 20;
            else if (sc == "range") duration = 600;
            else if (sc == "downlink-loss") duration = 600;
            else duration = o_.start + 30;
        }
        const bool geometry = sc == "range";
        const double max_km = o_.max_km > 0 ? o_.max_km : 1.3 * uplink_limit_km();
        const uint32_t interval = up_->interval_us;
        const uint64_t slots = (uint64_t)(duration * 1e6 / interval);
        const int loops = std::max<int>(1, interval / 1000);
        std::normal_distribution<double> norm(0, 1);
        std::uniform_real_distribution<double> uni(0, 1);
        double shadow = 0, next_shadow = 0, next_branch = 0;
        uint32_t last_frames = 0, last_rc_ms = 0, up_sent = 0, up_got = 0, dn_sent = 0, dn_got = 0;
        bool rebooted = false, in_gap = false, have_rc = false;
        double next_csv = 0;
        uint32_t ch[16];

        for (uint64_t k = 0; k < slots; ++k) {
            const double t = k * (double)interval / 1e6;
            const uint32_t ms = (uint32_t)(k * (uint64_t)interval / 1000);
            const bool window = t >= o_.start && t < o_.start + o_.length;

            if (!rebooted && t >= o_.start && (sc == "rxreboot" || sc == "txreboot")) {
                (sc == "rxreboot" ? rx_ : tx_).api->reboot(ms);
                rebooted = true;
            }
            if (geometry && t >= next_shadow) {
                const double a = exp(-0.1 / o_.shadow_tau);
                shadow = a * shadow + sqrt(1 - a * a) * o_.shadow_db * norm(rng_);
                next_shadow += 0.1;
            }
            const double km = geometry ? std::max(0.05, max_km * sin(M_PI * t / duration)) : 0.1;
            if (geometry && t >= next_branch) {
                // Per-antenna / per-frequency slow fading (polarisation, pattern, multipath).
                const double a = exp(-0.1 / 0.5);
                for (double &b : branch) b = a * b + sqrt(1 - a * a) * 3.0 * norm(rng_);
                next_branch += 0.1;
            }
            const double path_a = fspl(km, p_.mhz) + o_.env_loss - shadow;
            const double path_b = fspl(km, mhz_b_) + o_.env_loss - shadow;
            const double m_up = tx_dbm_ + 2 * o_.gain - path_a - rx_rate_->sensitivity_dbm;
            const double m_dn = rx_dbm_ + 2 * o_.gain - path_a - up_->sensitivity_dbm;
            const double m_up_b = m_up - (path_b - path_a), m_dn_b = m_dn - (path_b - path_a);

            // Sticks: slow sweeps on CH1-4, arm high on CH5, the rest centred.
            for (int i = 0; i < 16; ++i) ch[i] = 992;
            for (int i = 0; i < 4; ++i) ch[i] = 992 + (uint32_t)lround(700 * sin(2 * M_PI * (t / (2.0 + i)) + i));
            ch[4] = 1811;
            tx_.api->set_channels(ch);

            tx_.api->slot(ms);
            rx_.api->slot(ms);
            uint8_t up[16], up2[16], dn[16], dn2[16];
            const int nu = tx_.api->transmit(up);
            const int nd = rx_.api->transmit(dn);
            const bool nu2 = nu && tx_.api->transmit2(up2);
            const bool nd2 = nd && rx_.api->transmit2(dn2);
            // One RF trial per receiving radio. Branch k of a direction uses slow-fade
            // branch[k] (uplink) or branch[2 + k] (downlink); Gemini branch 1 is the
            // second frequency. Delivery also needs the radio on the sender's channel.
            auto trial = [&](bool uplink, int k) {
                const bool second = su_.gemini && k == 1;
                const double m = uplink ? (second ? m_up_b : m_up) : (second ? m_dn_b : m_dn);
                if (sc == "downlink-loss") return uni(rng_) >= (uplink ? o_.ul_loss : o_.dl_loss);
                if (window && (sc == "full-blackout" || (!uplink && (sc == "blackout" || sc == "forged-idle")))) return false;
                const double fade = geometry ? branch[(uplink ? 0 : 2) + k] + o_.fast_db * norm(rng_) : 0;
                return uni(rng_) < 1 / (1 + exp(-(m + fade)));
            };
            auto exchange = [&](bool uplink, const uint8_t *a, const uint8_t *b, const Endpoint &to,
                                const Endpoint &from, uint32_t &sent, uint32_t &got) {
                const int branches = uplink ? su_.rx_branches : su_.tx_branches;
                const uint8_t *pkt[2] = {nullptr, nullptr};
                bool rf = false;
                for (int k = 0; k < branches; ++k) {
                    if (uplink && su_.rx_switch && k != rx_ant_) continue;
                    if (!trial(uplink, k)) continue;
                    rf = true;
                    const bool second = su_.gemini && k == 1;
                    const bool on = second ? to.api->channel2() == from.api->channel2()
                                           : to.api->channel() == from.api->channel();
                    if (on) pkt[k] = second ? b : a;
                }
                if (uplink && su_.rx_switch && !rf) rx_ant_ ^= 1; // updateDiversity(): switch after a miss
                ++sent;
                if (pkt[0] || pkt[1]) ++got; // delivered: RF success on the sender's channel
                if (pkt[0] && pkt[1] && !getenv("SIM_FIXED_ORDER") && uni(rng_) < 0.5) std::swap(pkt[0], pkt[1]); // which IRQ fires first
                if (!pkt[0]) std::swap(pkt[0], pkt[1]);
                if (pkt[0]) to.api->receive(pkt[0], pkt[1], ms);
            };
            if (nu && !nd) exchange(true, up, nu2 ? up2 : up, rx_, tx_, up_sent, up_got);
            if (nd && !nu) exchange(false, dn, nd2 ? dn2 : dn, tx_, rx_, dn_sent, dn_got);
            // Attacker: while the real downlink is jammed, answer every TX listening slot
            // with a forged idle envelope (it needs only the CRC seed, sent in clear in SYNC).
            if (sc == "forged-idle" && window && !nu) {
                uint8_t f[16];
                if (rx_.api->forge_idle(f)) tx_.api->receive(f, nullptr, ms);
            }
            for (int i = 0; i < loops; ++i) {
                const uint32_t lm = (uint32_t)((k * (uint64_t)interval + (uint64_t)i * interval / loops) / 1000);
                tx_.api->loop(lm);
                rx_.api->loop(lm);
            }

            EpStatus rs, ts;
            rx_.api->status(&rs);
            tx_.api->status(&ts);
            if (getenv("SIM_TRACE") && t >= o_.start - 0.05) {
                static int pst = -1, prd = -1, pts = -1, ptr = -1, ptd = -1; static uint32_t pss = 0, prs = 0, prc = 0;
                const bool first_rc = rs.rc_frames && !prc;
                if (rs.state != pst || rs.session_ready != prd || ts.state != ptd || ts.session_ready != ptr ||
                    ts.tlm_denom != (uint8_t)pts || first_rc || (ts.sent_session != pss && !pss) || (rs.sent_session != prs && !prs))
                    printf("t=%.3f rx[state=%d ready=%d sess_tx=%u rc=%u] tx[state=%d ready=%d tlm=1:%u sess_tx=%u sessions=%u]\n",
                           t - o_.start, rs.state, rs.session_ready, rs.sent_session, rs.rc_frames, ts.state, ts.session_ready,
                           ts.tlm_denom, ts.sent_session, ts.sessions);
                pst = rs.state; prd = rs.session_ready; ptd = ts.state; ptr = ts.session_ready; pts = ts.tlm_denom;
                pss = ts.sent_session; prs = rs.sent_session; prc = rs.rc_frames;
            }
            const bool uplink_rc_slot = nu > 0;
            if (uplink_rc_slot) ++res.expected;
            // A reboot resets the RX counters; any change in the count is a delivery.
            if (rs.rc_frames != last_frames && rs.rc_frames != 0) {
                // CH1-12 are carried in the 8- and 13-byte modes used here. CH1-4 are full
                // resolution; on 8-byte packets the arm and aux switches are quantised (up to 19).
                for (int i = 0; i < 12; ++i)
                    if (std::abs((int)rs.channels[i] - (int)ch[i]) > (i < 4 || up_->packet_size == 13 ? 3 : 24)) {
                        ++res.channel_errors;
                        break;
                    }
                res.rc_frames += rs.rc_frames > last_frames ? rs.rc_frames - last_frames : rs.rc_frames;
                if (res.first_rc_s < 0) res.first_rc_s = t;
                if (have_rc) {
                    const double gap = ms - last_rc_ms;
                    if (gap > res.longest_gap_ms) res.longest_gap_ms = gap;
                    if (gap > 500) {
                        ++res.gaps_over_500;
                        res.no_control_s += gap / 1000.0;
                        if ((sc == "blackout" || sc == "forged-idle") && res.recovery_s < 0 && t >= o_.start + o_.length)
                            res.recovery_s = t - (o_.start + o_.length);
                    }
                }
                if ((sc == "rxreboot" || sc == "txreboot") && rebooted && res.recovery_s < 0 && t > o_.start)
                    res.recovery_s = t - o_.start;
                // Full blackout: first RC frame after the link returns.
                if (sc == "full-blackout" && res.recovery_s < 0 && t >= o_.start + o_.length)
                    res.recovery_s = t - (o_.start + o_.length);
                have_rc = true;
                last_rc_ms = ms;
                in_gap = false;
            }
            last_frames = rs.rc_frames;
            if (have_rc && ms - last_rc_ms > 500 && !in_gap) {
                in_gap = true;
                if (geometry && res.loss_km < 0 && t < duration / 2) res.loss_km = km;
            }
            if (csv && t >= next_csv) {
                fprintf(csv, "%s,%.2f,%.3f,%.1f,%.1f,%d,%d,%d,%u,%u,%u\n", res.firmware.c_str(), t, km, m_up, m_dn,
                        rs.state, ts.session_ready, rs.session_ready, have_rc ? ms - last_rc_ms : 0,
                        ts.tlm_denom, rs.tlm_denom);
                next_csv += 0.1;
            }
            if (k + 1 == slots) {
                // A gap still open at the end counts too.
                if (have_rc && ms - last_rc_ms > 500) {
                    const double gap = ms - last_rc_ms;
                    if (gap > res.longest_gap_ms) res.longest_gap_ms = gap;
                    ++res.gaps_over_500;
                    res.no_control_s += gap / 1000.0;
                }
                res.failsafes = rs.lost_connections;
                res.tlm_accepted = dn_got ? 100.0 * ts.recv_ok / dn_got : 0;
                res.key_drops = ts.key_drops;
                res.sessions = ts.sessions;
            }
        }
        res.up_ok = up_sent ? 100.0 * up_got / up_sent : 0;
        res.down_ok = dn_sent ? 100.0 * dn_got / dn_sent : 0;
        (void)max_km;
        return res;
    }

private:
    const Options &o_;
    const Preset &p_;
    const Setup &su_;
    bool murmur_;
    double mhz_b_;
    double branch[4] = {0, 0, 0, 0};
    int rx_ant_ = 0;
    std::mt19937_64 rng_;
    const SimRate *up_, *rx_rate_;
    Endpoint tx_, rx_;
    double tx_dbm_, rx_dbm_;
};

void usage()
{
    puts("linksim [--preset NAME] [--scenario blackout|full-blackout|forged-idle|range|rxreboot|txreboot|downlink-loss]\n"
         "        [--firmware murmur|stock|both] [--start S] [--length S] [--duration S]\n"
         "        [--tlm N] [--max-km KM] [--env-loss DB] [--tx-dbm DBM] [--rx-dbm DBM]\n"
         "        [--dl-loss P] [--ul-loss P] [--seed N] [--csv FILE] [--json] [--list]\n"
         "        [--setup single|switch|true|gemini|xband] [--family F --rate RATE_...] [--lib-dir DIR]\n"
         "        [--tx-family F] [--rx-family F]");
}

} // namespace

int main(int argc, char **argv)
{
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> const char * {
            if (i + 1 >= argc) { usage(); exit(2); }
            return argv[++i];
        };
        if (a == "--preset") o.preset = next();
        else if (a == "--scenario") o.scenario = next();
        else if (a == "--firmware") o.firmware = next();
        else if (a == "--start") o.start = atof(next());
        else if (a == "--length") o.length = atof(next());
        else if (a == "--duration") o.duration = atof(next());
        else if (a == "--tlm") o.tlm = atoi(next());
        else if (a == "--max-km") o.max_km = atof(next());
        else if (a == "--env-loss") o.env_loss = atof(next());
        else if (a == "--tx-dbm") o.tx_dbm = atof(next());
        else if (a == "--rx-dbm") o.rx_dbm = atof(next());
        else if (a == "--dl-loss") o.dl_loss = atof(next());
        else if (a == "--ul-loss") o.ul_loss = atof(next());
        else if (a == "--seed") o.seed = atoi(next());
        else if (a == "--csv") o.csv = next();
        else if (a == "--setup") o.setup = next();
        else if (a == "--family") o.family = next();
        else if (a == "--tx-family") o.tx_family = next();
        else if (a == "--rx-family") o.rx_family = next();
        else if (a == "--rate") o.rate = next();
        else if (a == "--lib-dir") o.lib_dir = next();
        else if (a == "--json") o.json = true;
        else if (a == "--list") {
            for (const auto &p : presets) printf("%-16s %s\n", p.name, p.description);
            for (const auto &su : setups) printf("setup %-10s %s\n", su.name, su.description);
            for (unsigned i = 0; i < sim_rate_count; ++i) printf("rate  %-7s %s\n", sim_rates[i].family, sim_rates[i].rate);
            return 0;
        } else { usage(); return 2; }
    }
    const Preset *preset = nullptr;
    Preset custom;
    std::string custom_desc;
    if (!o.rate.empty()) {
        // Same chip family at both ends unless --tx-family/--rx-family; 1 W TX, 100 mW telemetry.
        if (o.family.empty()) o.family = "LR1121";
        if (o.tx_family.empty()) o.tx_family = o.family;
        if (o.rx_family.empty()) o.rx_family = o.family;
        const SimRate *r = find_rate(o.tx_family.c_str(), o.rate.c_str());
        find_rate(o.rx_family.c_str(), o.rate.c_str()); // both ends must support the rate
        const bool g24 = r->band == 2;
        custom_desc = o.tx_family == o.rx_family ? o.tx_family + " " + o.rate
                                                 : o.tx_family + " to " + o.rx_family + " " + o.rate;
        custom = {"custom", custom_desc.c_str(), o.tx_family.c_str(), o.rx_family.c_str(), o.rate.c_str(),
                  g24 ? 2440.0 : 915.0, g24 ? 80 : 40, 30, 20, r->packet_size == 13 ? 2 : 0};
        preset = &custom;
    } else {
        for (const auto &p : presets)
            if (o.preset == p.name) preset = &p;
    }
    if (!preset) { fprintf(stderr, "unknown preset %s (try --list)\n", o.preset.c_str()); return 2; }
    const Setup *setup = nullptr;
    for (const auto &su : setups)
        if (o.setup == su.name) setup = &su;
    if (!setup) { fprintf(stderr, "unknown setup %s (try --list)\n", o.setup.c_str()); return 2; }
    if ((find_rate(preset->tx_family, preset->rate)->band == 3) != (setup->gemini == 2)) {
        fprintf(stderr, "Xband rates need --setup xband, and xband needs an Xband rate\n");
        return 2;
    }

    FILE *csv = nullptr;
    if (!o.csv.empty()) {
        csv = fopen(o.csv.c_str(), "w");
        fprintf(csv, "firmware,t_s,km,up_margin_db,down_margin_db,rx_state,tx_session,rx_session,rc_age_ms,tx_denom,rx_denom\n");
    }
    std::vector<bool> runs;
    if (o.firmware == "stock" || o.firmware == "both") runs.push_back(false);
    if (o.firmware == "murmur" || o.firmware == "both") runs.push_back(true);
    for (bool murmur : runs) {
        Sim sim(o, *preset, *setup, murmur);
        Result r = sim.run(csv);
        if (o.json) {
            printf("{\"preset\":\"%s\",\"tx_family\":\"%s\",\"rx_family\":\"%s\",\"setup\":\"%s\",\"scenario\":\"%s\",\"firmware\":\"%s\",\"tlm\":%d,\"seed\":%u,"
                   "\"rc_frames\":%u,\"expected_uplink\":%u,\"longest_gap_ms\":%.0f,\"gaps_over_500ms\":%u,"
                   "\"no_control_s\":%.2f,\"rx_failsafes\":%u,\"tx_key_drops\":%u,\"sessions\":%u,"
                   "\"recovery_s\":%.2f,\"loss_km\":%.2f,\"first_rc_s\":%.2f,\"uplink_ok_pct\":%.1f,"
                   "\"downlink_ok_pct\":%.1f,\"tlm_accepted_pct\":%.1f,\"channel_errors\":%u,"
                   "\"uplink_limit_km\":%.2f,\"downlink_limit_km\":%.2f}\n",
                   preset->name, preset->tx_family, preset->rx_family, setup->name, o.scenario.c_str(), r.firmware.c_str(), o.tlm, o.seed, r.rc_frames, r.expected,
                   r.longest_gap_ms, r.gaps_over_500, r.no_control_s, r.failsafes, r.key_drops, r.sessions,
                   r.recovery_s, r.loss_km, r.first_rc_s, r.up_ok, r.down_ok, r.tlm_accepted, r.channel_errors,
                   sim.uplink_limit_km(), sim.downlink_limit_km());
        } else {
            printf("%s | %s | %s | %s\n", preset->description, setup->description, o.scenario.c_str(),
                   r.firmware.c_str());
            printf("  RC frames delivered   %u (first at %.2f s)\n", r.rc_frames, r.first_rc_s);
            printf("  longest control gap   %.0f ms, gaps over 500 ms: %u, time without control %.2f s\n",
                   r.longest_gap_ms, r.gaps_over_500, r.no_control_s);
            printf("  receiver failsafes    %u, TX key drops %u, sessions %u\n", r.failsafes, r.key_drops, r.sessions);
            printf("  packets received      uplink %.1f%%, downlink %.1f%%, channel errors %u\n",
                   r.up_ok, r.down_ok, r.channel_errors);
            printf("  telemetry accepted    %.1f%% of received downlink slots\n", r.tlm_accepted);
            if (r.recovery_s >= 0) printf("  recovery              %.2f s\n", r.recovery_s);
            if (o.scenario == "range")
                printf("  control lost at       %.2f km (uplink limit %.2f km, downlink limit %.2f km)\n",
                       r.loss_km, sim.uplink_limit_km(), sim.downlink_limit_km());
        }
    }
    if (csv) fclose(csv);
    return 0;
}
