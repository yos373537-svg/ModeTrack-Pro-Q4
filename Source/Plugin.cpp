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
            for (int i = 0; i < n; ++i) { const float g = out.getNextValue(); l[i] *= g; r[i] *= g; }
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
        g.fillAll (kBg);
        g.setFont (11.0f);
        for (float f : { 20.f, 50.f, 100.f, 200.f, 500.f, 1000.f, 2000.f, 5000.f, 10000.f, 20000.f }) {
            g.setColour (Colours::white.withAlpha (0.08f)); g.drawVerticalLine ((int) x (f), 0, (float) getHeight());
            g.setColour (Colours::grey); g.drawText (f < 1000 ? String ((int) f) : String ((int) f / 1000) + "k", (int) x (f) + 3, getHeight() - 16, 40, 14, Justification::left);
        }
        for (int db = -18; db <= 18; db += 6) {
            g.setColour (Colours::white.withAlpha (db == 0 ? 0.25f : 0.08f)); g.drawHorizontalLine ((int) y ((float) db), 0, (float) getWidth());
        }
        const double sr = p.getSampleRate() > 0 ? p.getSampleRate() : 48000.0;
        std::vector<mt::Coefs> cs;   // curva de la vista estéreo: suma de todas las bandas activas
        for (int b = 0; b < kBands; ++b) { auto q = p.params (b); if (q.on) cs.push_back (mt::Coefs::make (q.type, sr, q.freq, q.gain, q.q)); }
        Path path;
        for (int px = 0; px <= getWidth(); px += 2) {
            double db = 0; for (auto& c : cs) db += c.magnitudeDb (sr, freq ((float) px));
            const float py = y ((float) jlimit (-30.0, 30.0, db));
            if (px == 0) path.startNewSubPath (0, py); else path.lineTo ((float) px, py);
        }
        g.setColour (kAmber); g.strokePath (path, PathStrokeType (2.2f));
        for (int b = 0; b < kBands; ++b) {
            auto q = p.params (b); if (! q.on) continue;
            auto dot = Rectangle<float> (16, 16).withCentre (point (b));
            g.setColour (Colour::fromHSV (std::fmod (0.09f + b * 0.13f, 1.0f), 0.7f, 0.95f, 1)); g.fillEllipse (dot);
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

class Editor : public AudioProcessorEditor {
public:
    explicit Editor (Proc& pr) : AudioProcessorEditor (pr), p (pr), graph (pr) {
        addAndMakeVisible (graph);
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
    void paint (Graphics& g) override { g.fillAll (kPanel); }
    void resized() override {
        p.state.state.setProperty ("w", getWidth(), nullptr); p.state.state.setProperty ("h", getHeight(), nullptr);
        auto r = getLocalBounds().reduced (8); auto row = r.removeFromBottom (110);
        graph.setBounds (r);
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
    void bind() {
        const char* keys[] = { "freq", "gain", "q", "thr", "range", "ratio", "knee", "att", "rel" };
        for (int i = 0; i < 9; ++i) {
            att[i].reset();
            knob[i].setEnabled (graph.sel >= 0);
            if (graph.sel >= 0) att[i] = std::make_unique<Att> (p.state, pid (graph.sel, keys[i]), knob[i]);
        }
    }
    Proc& p; Graph graph; Slider knob[10]; Label label[10]; std::unique_ptr<Att> att[10];
};
AudioProcessorEditor* Proc::createEditor() { return new Editor (*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Proc(); }
