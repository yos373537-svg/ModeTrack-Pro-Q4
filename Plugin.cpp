#include <juce_audio_utils/juce_audio_utils.h>
#include "Dsp.h"
using namespace juce;
constexpr int kBands = 24;
static const StringArray kTypes { "Bell", "Low Shelf", "High Shelf", "High Pass", "Low Pass", "Notch", "Band Pass", "Tilt Shelf", "All Pass" };
static const StringArray kChans { "Stereo", "Left", "Right", "Mid", "Side" };
static const char* kKeys[] = { "on", "dyn", "type", "chan", "freq", "gain", "q", "thr", "range", "ratio", "knee", "att", "rel" };
static String pid (int band, const char* key) { return String (key) + String (band); }

static AudioProcessorValueTreeState::ParameterLayout layout() {
    AudioProcessorValueTreeState::ParameterLayout l;
    auto num = [&] (const String& id, float lo, float hi, float def, float centre = 0) {
        NormalisableRange<float> r (lo, hi);
        if (centre > 0) r.setSkewForCentre (centre);
        l.add (std::make_unique<AudioParameterFloat> (ParameterID { id, 1 }, id, r, def));
    };
    for (int i = 0; i < kBands; ++i) {
        for (auto k : { "on", "dyn" }) l.add (std::make_unique<AudioParameterBool> (ParameterID { pid (i, k), 1 }, pid (i, k), false));
        l.add (std::make_unique<AudioParameterChoice> (ParameterID { pid (i, "type"), 1 }, pid (i, "type"), kTypes, 0));
        l.add (std::make_unique<AudioParameterChoice> (ParameterID { pid (i, "chan"), 1 }, pid (i, "chan"), kChans, 0));
        num (pid (i, "freq"), 10, 22000, 1000, 640); num (pid (i, "gain"), -24, 24, 0); num (pid (i, "q"), 0.1f, 30, 0.707f, 1);
        num (pid (i, "thr"), -80, 0, -24); num (pid (i, "range"), -24, 24, -6); num (pid (i, "ratio"), 1, 20, 4, 4);
        num (pid (i, "knee"), 0, 24, 6); num (pid (i, "att"), 0.1f, 200, 10, 20); num (pid (i, "rel"), 5, 2000, 120, 200);
    }
    num ("out", -24, 24, 0);
    return l;
}

class Proc : public AudioProcessor {
public:
    UndoManager undo;
    static constexpr int kFft = 4096;
    std::atomic<float> dynNow[kBands] {}, ring[kFft] {};
    std::atomic<int> ringPos { 0 };
    AudioProcessorValueTreeState state { *this, &undo, "PROQ4", layout() };
    Proc() : AudioProcessor (BusesProperties().withInput ("In", AudioChannelSet::stereo()).withOutput ("Out", AudioChannelSet::stereo())
                             .withInput ("Sidechain", AudioChannelSet::stereo(), false)) {
        for (int b = 0; b < kBands; ++b)
            for (int k = 0; k < 13; ++k) raw[b][k] = state.getRawParameterValue (pid (b, kKeys[k]));
    }
    mt::Params params (int b) const {
        auto v = [&] (int k) { return raw[b][k]->load(); };
        return { v (0) > .5f, v (1) > .5f, (int) v (2), (int) v (3), v (4), v (5), v (6), v (7), v (8), v (9), v (10), v (11), v (12) };
    }
    void prepareToPlay (double sr, int) override {
        for (auto& b : bands) b.prepare (sr);
        out.reset (sr, 0.02);
    }
    void releaseResources() override {}
    bool isBusesLayoutSupported (const BusesLayout& l) const override {
        return l.getMainInputChannelSet() == AudioChannelSet::stereo() && l.getMainOutputChannelSet() == AudioChannelSet::stereo();
    }
    void processBlock (AudioBuffer<float>& buf, MidiBuffer&) override {
        ScopedNoDenormals nd;
        auto main = getBusBuffer (buf, true, 0), side = getBusBuffer (buf, true, 1);
        const bool ext = side.getNumChannels() > 0;
        float kl[32], kr[32];
        out.setTargetValue (Decibels::decibelsToGain (state.getRawParameterValue ("out")->load()));
        for (int pos = 0; pos < buf.getNumSamples(); pos += 32) {
            const int n = jmin (32, buf.getNumSamples() - pos);
            float* l = main.getWritePointer (0, pos); float* r = main.getWritePointer (1, pos);
            // La detección usa la señal sin ecualizar (o el sidechain externo).
            FloatVectorOperations::copy (kl, ext ? side.getReadPointer (0, pos) : l, n);
            FloatVectorOperations::copy (kr, ext ? side.getReadPointer (side.getNumChannels() > 1 ? 1 : 0, pos) : r, n);
            for (int b = 0; b < kBands; ++b) bands[b].process (l, r, kl, kr, n, params (b));
            for (int i = 0; i < n; ++i) {
                const float g = out.getNextValue(); l[i] *= g; r[i] *= g;
                const int w = ringPos.load (std::memory_order_relaxed);
                ring[w].store (0.5f * (l[i] + r[i]), std::memory_order_relaxed);
                ringPos.store ((w + 1) % kFft, std::memory_order_relaxed);
            }
            for (int b = 0; b < kBands; ++b) dynNow[b].store ((float) bands[b].live, std::memory_order_relaxed);
        }
    }
    AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const String getName() const override { return "ModeTrack Pro-Q4"; }
    bool acceptsMidi() const override { return false; }
    bool producesMidi() const override { return false; }
    double getTailLengthSeconds() const override { return 0; }
    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram (int) override {}
    const String getProgramName (int) override { return {}; }
    void changeProgramName (int, const String&) override {}
    void getStateInformation (MemoryBlock& m) override { if (auto x = state.copyState().createXml()) copyXmlToBinary (*x, m); }
    void setStateInformation (const void* d, int n) override {
        if (auto x = getXmlFromBinary (d, n)) if (x->hasTagName (state.state.getType())) state.replaceState (ValueTree::fromXml (*x));
    }
private:
    mt::Band bands[kBands];
    std::atomic<float>* raw[kBands][13];
    SmoothedValue<float> out;
};

const Colour kBg (0xff101012), kPanel (0xff1c1c20), kAmber (0xffe0a030);

class Graph : public Component, private Timer {
public:
    int sel = -1;
    std::function<void()> onSelect;
    explicit Graph (Proc& pr) : p (pr) { startTimerHz (30); }
    void paint (Graphics& g) override {
        const float W = (float) getWidth(), H = (float) getHeight();
        g.setGradientFill (ColourGradient (Colour (0xff17171b), 0, 0, Colour (0xff09090a), 0, H, false)); g.fillAll();
        const double sr = p.getSampleRate() > 0 ? p.getSampleRate() : 48000.0;
        analyse (sr);
        g.setColour (Colours::white.withAlpha (0.07f)); g.fillPath (spectrum);
        g.setColour (Colours::white.withAlpha (0.25f)); g.strokePath (specLine, PathStrokeType (1.0f));
        g.setFont (11.0f);
        for (float f : { 20.f, 50.f, 100.f, 200.f, 500.f, 1000.f, 2000.f, 5000.f, 10000.f, 20000.f }) {
            g.setColour (Colours::white.withAlpha (0.07f)); g.drawVerticalLine ((int) x (f), 0, H);
            g.setColour (Colours::grey); g.drawText (f < 1000 ? String ((int) f) : String ((int) f / 1000) + "k", (int) x (f) + 3, getHeight() - 16, 40, 14, Justification::left);
        }
        for (int db = -18; db <= 18; db += 6) {
            g.setColour (Colours::white.withAlpha (db == 0 ? 0.22f : 0.07f)); g.drawHorizontalLine ((int) y ((float) db), 0, W);
            g.setColour (Colours::grey); g.drawText (String (db), getWidth() - 30, (int) y ((float) db) - 13, 26, 12, Justification::right);
        }
        auto curve = [&] (const std::vector<mt::Coefs>& cs) {
            Path path;
            for (int px = 0; px <= getWidth() + 1; px += 2) {
                double db = 0; for (auto& c : cs) db += c.magnitudeDb (sr, freq ((float) px));
                const float py = y ((float) jlimit (-30.0, 30.0, db));
                if (px == 0) path.startNewSubPath (0, py); else path.lineTo ((float) px, py);
            }
            return path;
        };
        std::vector<mt::Coefs> still, live;
        for (int b = 0; b < kBands; ++b) {
            auto q = p.params (b); if (! q.on) continue;
            const float d = p.dynNow[b].load();
            still.push_back (mt::Coefs::make (q.type, sr, q.freq, q.gain, q.q));
            live.push_back (mt::Coefs::make (q.type, sr, q.freq, q.gain + d, q.q));
            Path area = curve ({ live.back() });
            g.setColour (colour (b).withAlpha (b == sel ? 0.9f : 0.45f)); g.strokePath (area, PathStrokeType (1.2f));
            area.lineTo (W + 2, y (0)); area.lineTo (0, y (0)); area.closeSubPath();
            g.setColour (colour (b).withAlpha (b == sel ? 0.22f : 0.10f)); g.fillPath (area);
        }
        g.setColour (Colours::white.withAlpha (0.25f)); g.strokePath (curve (still), PathStrokeType (1.0f));
        const Path total = curve (live);
        g.setColour (kAmber.withAlpha (0.25f)); g.strokePath (total, PathStrokeType (7.0f));
        g.setColour (kAmber); g.strokePath (total, PathStrokeType (2.2f));
        for (int b = 0; b < kBands; ++b) {
            auto q = p.params (b); if (! q.on) continue;
            const auto at = point (b);
            auto dot = Rectangle<float> (18, 18).withCentre (at);
            if (q.dyn) {   // línea hasta el rango máximo y anillo en la ganancia en vivo
                const float now = y ((float) q.gain + p.dynNow[b].load());
                g.setColour (colour (b).withAlpha (0.6f)); g.drawLine (at.x, at.y, at.x, y ((float) (q.gain + q.range)), 1.5f);
                g.drawEllipse (Rectangle<float> (12, 12).withCentre ({ at.x, now }), 2.5f);
            }
            g.setColour (colour (b)); g.fillEllipse (dot);
            if (b == sel) { g.setColour (Colours::white); g.drawEllipse (dot.expanded (3), 1.5f); }
            g.setColour (Colours::black); g.drawText (String (b + 1), dot, Justification::centred);
        }
    }
    void mouseDown (const MouseEvent& e) override {
        p.undo.beginNewTransaction();
        const int hit = find (e.position);
        select (hit);
        if (hit < 0) return;
        if (e.mods.isPopupMenu()) { menu (hit); return; }
        drag = hit; gesture (true);
    }
    void mouseDrag (const MouseEvent& e) override {
        if (drag < 0) return;
        set (drag, "freq", freq (e.position.x)); set (drag, "gain", jlimit (-24.f, 24.f, (getHeight() / 2.f - e.position.y) / (getHeight() / 2.f) * 24.f));
    }
    void mouseUp (const MouseEvent&) override { if (drag >= 0) gesture (false); drag = -1; }
    void mouseDoubleClick (const MouseEvent& e) override {
        if (find (e.position) >= 0) return;
        const int b = freeBand(); if (b < 0) return;
        set (b, "freq", freq (e.position.x)); set (b, "gain", (getHeight() / 2.f - e.position.y) / (getHeight() / 2.f) * 24.f);
        set (b, "on", 1); select (b);
    }
    void mouseWheelMove (const MouseEvent&, const MouseWheelDetails& w) override {
        if (sel >= 0) set (sel, "q", jlimit (0.1f, 30.f, p.params (sel).q > 0 ? (float) (p.params (sel).q * std::pow (2.0, w.deltaY)) : 1.f));
    }
private:
    Proc& p; int drag = -1;
    Path spectrum, specLine;
    std::vector<float> level = std::vector<float> (Proc::kFft / 2, -100.0f);
    static Colour colour (int b) { return Colour::fromHSV (std::fmod (0.09f + b * 0.13f, 1.0f), 0.7f, 0.95f, 1); }
    void analyse (double sr) {
        constexpr int N = Proc::kFft;
        std::vector<std::complex<float>> a (N);
        const int w = p.ringPos.load();
        for (int i = 0; i < N; ++i) a[i] = p.ring[(w + i) % N].load() * (0.5f - 0.5f * std::cos (MathConstants<float>::twoPi * i / N));
        for (int i = 1, j = 0; i < N; ++i) { int bit = N >> 1; for (; j & bit; bit >>= 1) j ^= bit; j |= bit; if (i < j) std::swap (a[i], a[j]); }
        for (int len = 2; len <= N; len <<= 1) {
            const auto step = std::polar (1.0f, -MathConstants<float>::twoPi / len);
            for (int i = 0; i < N; i += len) { std::complex<float> t (1, 0);
                for (int k = 0; k < len / 2; ++k, t *= step) { const auto u = a[i + k], v = a[i + k + len / 2] * t; a[i + k] = u + v; a[i + k + len / 2] = u - v; } }
        }
        spectrum.clear(); specLine.clear();
        const float H = (float) getHeight(); spectrum.startNewSubPath (0, H); bool started = false;
        for (int i = 1; i < N / 2; ++i) {
            const float db = Decibels::gainToDecibels (std::abs (a[i]) * 4.0f / N, -100.0f);
            level[i] = jmax (db, level[i] - 1.5f);
            const float f = (float) (i * sr / N); if (f < 10 || f > 22000) continue;
            const float px = x (f), py = jlimit (0.0f, H, -level[i] / 90.0f * H);
            spectrum.lineTo (px, py); if (! started) { specLine.startNewSubPath (px, py); started = true; } else specLine.lineTo (px, py);
        }
        spectrum.lineTo ((float) getWidth(), H); spectrum.closeSubPath();
    }
    float x (float f) const { return getWidth() * std::log (f / 10.f) / std::log (2200.f); }
    float freq (float px) const { return jlimit (10.f, 22000.f, 10.f * std::pow (2200.f, px / getWidth())); }
    float y (float db) const { return getHeight() / 2.f * (1 - db / 24.f); }
    Point<float> point (int b) const { auto q = p.params (b); return { x ((float) q.freq), y ((float) q.gain) }; }
    int find (Point<float> at) const { for (int b = kBands; --b >= 0;) if (p.params (b).on && point (b).getDistanceFrom (at) < 12) return b; return -1; }
    int freeBand() const { for (int b = 0; b < kBands; ++b) if (! p.params (b).on) return b; return -1; }
    void set (int b, const char* k, float v) { auto* q = p.state.getParameter (pid (b, k)); q->setValueNotifyingHost (q->convertTo0to1 (v)); }
    void gesture (bool begin) { for (auto k : { "freq", "gain" }) { auto* q = p.state.getParameter (pid (drag, k)); if (begin) q->beginChangeGesture(); else q->endChangeGesture(); } }
    void select (int b) { sel = b; if (onSelect) onSelect(); }
    void menu (int b) {
        PopupMenu m, types, chans;
        for (int i = 0; i < kTypes.size(); ++i) types.addItem (100 + i, kTypes[i]);
        for (int i = 0; i < kChans.size(); ++i) chans.addItem (200 + i, kChans[i]);
        m.addSubMenu ("Tipo", types); m.addSubMenu ("Canal", chans);
        m.addItem (1, "Dynamic EQ", true, p.params (b).dyn); m.addItem (2, "Duplicar"); m.addItem (3, "Eliminar");
        m.showMenuAsync (PopupMenu::Options(), [safe = SafePointer<Graph> (this), b] (int r) {
            if (safe == nullptr || r == 0) return;
            auto& s = *safe;
            if (r >= 200) s.set (b, "chan", (float) (r - 200));
            else if (r >= 100) s.set (b, "type", (float) (r - 100));
            else if (r == 1) s.set (b, "dyn", s.p.params (b).dyn ? 0.f : 1.f);
            else if (r == 3) { s.set (b, "on", 0); s.select (-1); }
            else if (const int n = s.freeBand(); n >= 0) {
                for (auto k : kKeys) s.set (n, k, s.p.state.getRawParameterValue (pid (b, k))->load());
                s.select (n);
            }
        });
    }
    void timerCallback() override { repaint(); }
};

struct Look : LookAndFeel_V4 {
    Look() {
        setColour (TextButton::buttonColourId, Colour (0xff2a2a30)); setColour (TextButton::buttonOnColourId, kAmber);
        setColour (TextButton::textColourOnId, Colours::black); setColour (ComboBox::backgroundColourId, Colour (0xff2a2a30));
        setColour (Slider::textBoxOutlineColourId, Colours::transparentBlack);
    }
    void drawRotarySlider (Graphics& g, int x, int y, int w, int h, float pos, float a0, float a1, Slider& s) override {
        const auto box = Rectangle<int> (x, y, w, h).toFloat();
        const float r = jmin (box.getWidth(), box.getHeight()) / 2 - 3, a = a0 + pos * (a1 - a0), al = s.isEnabled() ? 1.0f : 0.3f;
        const auto c = box.getCentre();
        Path back, val;
        back.addCentredArc (c.x, c.y, r, r, 0, a0, a1, true); val.addCentredArc (c.x, c.y, r, r, 0, a0, a, true);
        g.setColour (Colours::black.withAlpha (al)); g.strokePath (back, PathStrokeType (3.5f));
        g.setColour (kAmber.withAlpha (al)); g.strokePath (val, PathStrokeType (3.5f));
        g.setGradientFill (ColourGradient (Colour (0xff45454d), c.x, c.y - r, Colour (0xff151518), c.x, c.y + r, false));
        g.fillEllipse (Rectangle<float> (2 * r - 9, 2 * r - 9).withCentre (c));
        g.setColour (Colours::white.withAlpha (al)); g.drawLine (Line<float> (c.getPointOnCircumference (r * 0.3f, a), c.getPointOnCircumference (r - 6, a)), 2.0f);
    }
};

class Editor : public AudioProcessorEditor, private Timer {
public:
    explicit Editor (Proc& pr) : AudioProcessorEditor (pr), p (pr), graph (pr) {
        setLookAndFeel (&look);
        addAndMakeVisible (graph);
        for (Component* c : std::initializer_list<Component*> { &dynButton, &typeBox, &chanBox, &delButton }) addAndMakeVisible (c);
        typeBox.addItemList (kTypes, 1); chanBox.addItemList (kChans, 1);
        dynButton.setClickingTogglesState (true);
        delButton.onClick = [this] {
            if (graph.sel < 0) return;
            auto* on = p.state.getParameter (pid (graph.sel, "on")); on->setValueNotifyingHost (0);
            graph.sel = -1; bind();
        };
        startTimerHz (10);
        const char* names[] = { "Freq", "Gain", "Q", "Thresh", "Range", "Ratio", "Knee", "Attack", "Release", "Output" };
        for (int i = 0; i < 10; ++i) {
            knob[i].setSliderStyle (Slider::RotaryHorizontalVerticalDrag);
            knob[i].setTextBoxStyle (Slider::TextBoxBelow, false, 66, 18);
            knob[i].setColour (Slider::rotarySliderFillColourId, kAmber); knob[i].setColour (Slider::thumbColourId, kAmber);
            label[i].setText (names[i], dontSendNotification); label[i].setJustificationType (Justification::centred);
            addAndMakeVisible (knob[i]); addAndMakeVisible (label[i]);
        }
        att[9] = std::make_unique<Att> (p.state, "out", knob[9]);
        graph.onSelect = [this] { bind(); };
        bind();
        setWantsKeyboardFocus (true); setResizable (true, true); setResizeLimits (640, 400, 2400, 1500);
        setSize ((int) p.state.state.getProperty ("w", 960), (int) p.state.state.getProperty ("h", 580));
    }
    ~Editor() override { setLookAndFeel (nullptr); }
    void paint (Graphics& g) override {
        g.fillAll (kPanel);
        g.setColour (kAmber); g.setFont (Font (FontOptions (18.0f, Font::bold)));
        g.drawText ("MODETRACK  PRO-Q4", 14, 8, 260, 26, Justification::centredLeft);
    }
    void resized() override {
        p.state.state.setProperty ("w", getWidth(), nullptr); p.state.state.setProperty ("h", getHeight(), nullptr);
        auto r = getLocalBounds().reduced (8); auto row = r.removeFromBottom (110);
        auto top = r.removeFromTop (32);
        delButton.setBounds (top.removeFromRight (90).reduced (3)); chanBox.setBounds (top.removeFromRight (100).reduced (3));
        typeBox.setBounds (top.removeFromRight (130).reduced (3)); dynButton.setBounds (top.removeFromRight (110).reduced (3));
        graph.setBounds (r.withTrimmedTop (4));
        const int w = row.getWidth() / 10;
        for (int i = 0; i < 10; ++i) { auto c = row.removeFromLeft (w); label[i].setBounds (c.removeFromTop (20)); knob[i].setBounds (c); }
    }
    bool keyPressed (const KeyPress& k) override {
        if (! k.getModifiers().isCommandDown() || k.getKeyCode() != 'Z') return false;
        if (k.getModifiers().isShiftDown()) p.undo.redo(); else p.undo.undo();
        return true;
    }
private:
    using Att = AudioProcessorValueTreeState::SliderAttachment;
    void timerCallback() override {   // atenúa lo que no aplica a la banda elegida
        const int b = graph.sel;
        const bool has = b >= 0, can = has && (p.params (b).type <= mt::HighShelf || p.params (b).type == mt::Tilt);
        dynButton.setEnabled (can); typeBox.setEnabled (has); chanBox.setEnabled (has); delButton.setEnabled (has);
        for (int i = 3; i < 9; ++i) knob[i].setEnabled (can && p.params (b).dyn);
    }
    void bind() {
        dynAtt.reset(); typeAtt.reset(); chanAtt.reset();
        if (graph.sel >= 0) {
            dynAtt = std::make_unique<AudioProcessorValueTreeState::ButtonAttachment> (p.state, pid (graph.sel, "dyn"), dynButton);
            typeAtt = std::make_unique<AudioProcessorValueTreeState::ComboBoxAttachment> (p.state, pid (graph.sel, "type"), typeBox);
            chanAtt = std::make_unique<AudioProcessorValueTreeState::ComboBoxAttachment> (p.state, pid (graph.sel, "chan"), chanBox);
        }
        const char* keys[] = { "freq", "gain", "q", "thr", "range", "ratio", "knee", "att", "rel" };
        for (int i = 0; i < 9; ++i) {
            att[i].reset();
            knob[i].setEnabled (graph.sel >= 0);
            if (graph.sel >= 0) att[i] = std::make_unique<Att> (p.state, pid (graph.sel, keys[i]), knob[i]);
        }
    }
    Look look;
    TextButton dynButton { "DYNAMIC" }, delButton { "Eliminar" };
    ComboBox typeBox, chanBox;
    std::unique_ptr<AudioProcessorValueTreeState::ButtonAttachment> dynAtt;
    std::unique_ptr<AudioProcessorValueTreeState::ComboBoxAttachment> typeAtt, chanAtt;
    Proc& p; Graph graph; Slider knob[10]; Label label[10]; std::unique_ptr<Att> att[10];
};
AudioProcessorEditor* Proc::createEditor() { return new Editor (*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Proc(); }
