#include "../Source/Dsp.h"
#include <cstdio>
#include <vector>
using namespace mt;
static double measure (Params p, double hz, double amp = 0.5) {
    Band b; b.prepare (48000); double in = 0, out = 0;
    for (int blk = 0; blk < 3000; ++blk) {
        float l[32], r[32], kl[32], kr[32];
        for (int i = 0; i < 32; ++i) l[i] = r[i] = kl[i] = kr[i] = (float) (amp * std::sin (2 * kPi * hz * (blk * 32 + i) / 48000.0));
        double e = 0; for (float v : l) e += v * v;
        b.process (l, r, kl, kr, 32, p);
        if (blk > 1500) { in += e; for (float v : l) out += v * v; }
    }
    return 10 * std::log10 (out / in + 1e-20);
}
int main() {
    int fails = 0;
    auto check = [&] (const char* name, double got, double want, double tol) {
        const bool ok = std::abs (got - want) <= tol; fails += ! ok;
        std::printf ("%s %-22s %.2f dB (esperado %.2f)\n", ok ? "OK " : "MAL", name, got, want);
    };
    Params p; p.on = true; p.gain = 6; p.q = 1;
    check ("Bell +6 en 1k", measure (p, 1000), 6, 0.1);
    p.type = LowShelf;  check ("Low shelf en 30 Hz", measure (p, 30), 6, 0.2);
    p.type = HighShelf; check ("High shelf en 18k", measure (p, 18000), 6, 0.2);
    p.type = HighPass; p.q = 0.707; check ("High pass en corte", measure (p, 1000), -3.01, 0.1);
    p.type = AllPass;   check ("All pass plano", measure (p, 3000), 0, 0.1);
    p.type = Bell; p.gain = 0; p.q = 1; p.dyn = true; p.thresh = -40; p.range = -6;
    check ("Dinámico recorta", measure (p, 1000), -6, 0.3);
    check ("Dinámico bajo umbral", measure (p, 1000, 0.001), 0, 0.1);
    return fails;
}
