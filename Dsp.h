// Motor DSP sin dependencias de JUCE: filtros SVF (TPT) + EQ dinámico por banda.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>

namespace mt {
constexpr double kPi = 3.14159265358979323846;
enum Type { Bell, LowShelf, HighShelf, HighPass, LowPass, Notch, BandPass, Tilt, AllPass };
enum Chan { Stereo, Left, Right, Mid, Side };

struct Coefs {
    double g = 0.1, k = 1, m0 = 1, m1 = 0, m2 = 0;
    static Coefs make (int type, double fs, double f, double db, double q) {
        const double A = std::pow (10.0, db / 40.0);
        Coefs c;
        c.g = std::tan (kPi * std::min (f, fs * 0.49) / fs);
        c.k = 1.0 / q;
        switch (type) {
            case Bell:      c.k = 1.0 / (q * A); c.m1 = c.k * (A * A - 1); break;
            case LowShelf:  c.g /= std::sqrt (A); c.m1 = c.k * (A - 1); c.m2 = A * A - 1; break;
            case HighShelf:
            case Tilt:      c.g *= std::sqrt (A); c.m0 = A * A; c.m1 = c.k * (1 - A) * A; c.m2 = 1 - A * A;
                            if (type == Tilt) { c.m0 /= A; c.m1 /= A; c.m2 /= A; }
                            break;
            case HighPass:  c.m1 = -c.k; c.m2 = -1; break;
            case LowPass:   c.m0 = 0; c.m2 = 1; break;
            case Notch:     c.m1 = -c.k; break;
            case BandPass:  c.m0 = 0; c.m1 = c.k; break;
            case AllPass:   c.m1 = -2 * c.k; break;
            default: break;
        }
        return c;
    }
    double magnitudeDb (double fs, double f) const {   // para dibujar la curva
        const std::complex<double> s (0.0, std::tan (kPi * std::min (f, fs * 0.499) / fs) / g);
        const auto h = m0 + (m1 * s + m2) / (s * s + k * s + 1.0);
        return 20.0 * std::log10 (std::abs (h) + 1e-12);
    }
};

struct Svf {
    double s1 = 0, s2 = 0;
    double tick (double x, const Coefs& c) {
        const double a1 = 1.0 / (1.0 + c.g * (c.g + c.k)), a2 = c.g * a1, a3 = c.g * a2;
        const double v3 = x - s2, v1 = a1 * s1 + a2 * v3, v2 = s2 + a2 * s1 + a3 * v3;
        s1 = 2 * v1 - s1; s2 = 2 * v2 - s2;
        return c.m0 * x + c.m1 * v1 + c.m2 * v2;
    }
};

struct Params {
    bool on = false, dyn = false;
    int type = Bell, chan = Stereo;
    double freq = 1000, gain = 0, q = 0.707, thresh = -24, range = -6, ratio = 4, knee = 6, attack = 10, release = 120;
    int slope = 0;   // HP/LP: 0..3 = 12..48 dB/oct
};

inline int stages (int type, int slope) { return type == HighPass || type == LowPass ? slope + 1 : 1; }
inline double stageQ (double q, int s, int n) {   // Butterworth; Q ajusta la última etapa
    if (n == 1) return q;
    const double base = 1.0 / (2 * std::cos ((2 * s + 1) * kPi / (4 * n)));
    return s == n - 1 ? base * q / 0.7071 : base;
}

class Band {
public:
    void prepare (double sampleRate) { fs = sampleRate; reset(); }
    void reset() { for (auto& st : filt) st[0] = st[1] = {};
        det[0] = det[1] = {}; env = 0; mix = 0; live = 0; first = true; }

    // Procesar en bloques de 32 muestras como máximo. kl/kr = señal de detección.
    void process (float* l, float* r, const float* kl, const float* kr, int n, const Params& p) {
        if (! p.on && mix < 1e-4) { if (! first) reset(); return; }
        const double sm = 1.0 - std::exp (-n / (0.02 * fs));
        if (first) { f = p.freq; gn = p.gain; q = p.q; first = false; }
        f *= std::pow (p.freq / f, sm); gn += (p.gain - gn) * sm; q += (p.q - q) * sm;

        double dynDb = 0;
        const bool canDyn = p.type <= HighShelf || p.type == Tilt;
        if (p.dyn && canDyn) {
            const auto dc = Coefs::make (BandPass, fs, f, 0, q);
            const double att = std::exp (-1.0 / (p.attack * 0.001 * fs)), rel = std::exp (-1.0 / (p.release * 0.001 * fs));
            for (int i = 0; i < n; ++i) {
                const double x = std::max (std::abs (det[0].tick (kl[i], dc)), std::abs (det[1].tick (kr[i], dc)));
                const double a = x > env ? att : rel;
                env = a * env + (1 - a) * x;
            }
            const double over = 20 * std::log10 (env + 1e-9) - p.thresh, w = std::max (p.knee, 0.01);
            const double o = over <= -w / 2 ? 0 : over >= w / 2 ? over : (over + w / 2) * (over + w / 2) / (2 * w);
            dynDb = std::copysign (std::min (o * (1 - 1 / p.ratio), std::abs (p.range)), p.range);
        }

        live = dynDb;
        const int ns = stages (p.type, p.slope);
        Coefs c[4];
        for (int s = 0; s < ns; ++s) c[s] = Coefs::make (p.type, fs, f, gn + dynDb, stageQ (q, s, ns));
        auto run = [&] (int ch, double v) { for (int s = 0; s < ns; ++s) v = filt[s][ch].tick (v, c[s]); return v; };
        const double target = p.on ? 1.0 : 0.0, step = 1.0 / (0.005 * fs);
        for (int i = 0; i < n; ++i) {
            mix += std::clamp (target - mix, -step, step);
            double a = l[i], b = r[i];
            const bool ms = p.chan == Mid || p.chan == Side;
            if (ms) { const double m = 0.5 * (a + b), s = 0.5 * (a - b); a = m; b = s; }
            if (p.chan != Right && p.chan != Side) a += mix * (run (0, a) - a);
            if (p.chan != Left && p.chan != Mid)   b += mix * (run (1, b) - b);
            if (ms) { const double m = a, s = b; a = m + s; b = m - s; }
            l[i] = (float) a; r[i] = (float) b;
        }
    }
    double live = 0;   // ganancia dinámica actual en dB, para la interfaz
private:
    Svf filt[4][2], det[2];
    double fs = 48000, f = 1000, gn = 0, q = 0.707, env = 0, mix = 0;
    bool first = true;
};
}
