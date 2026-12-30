#include <juce_audio_utils/juce_audio_utils.h>
#include "Dsp.h"
using namespace juce;
constexpr int kBands = 24;
static const StringArray kTypes { "Bell", "Low Shelf", "High Shelf", "High Pass", "Low Pass", "Notch", "Band Pass", "Tilt Shelf", "All Pass" };
static const StringArray kChans { "Stereo", "Left", "Right", "Mid", "Side" };
static const char* kKeys[] = { "on", "dyn", "type", "chan", "freq", "gain", "q", "thr", "range", "ratio", "knee", "att", "rel", "byp", "slope" };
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
    for (int i = 0; i < kBands; ++i) {
        l.add (std::make_unique<AudioParameterBool> (ParameterID { pid (i, "byp"), 1 }, pid (i, "byp"), false));
        l.add (std::make_unique<AudioParameterChoice> (ParameterID { pid (i, "slope"), 1 }, pid (i, "slope"), StringArray { "12 dB/Oct", "24 dB/Oct", "36 dB/Oct", "48 dB/Oct" }, 0));
    }
    num ("out", -24, 24, 0);
    return l;
}

class Proc : public AudioProcessor {
public:
    UndoManager undo;
    std::atomic<int> solo { -1 };
    std::atomic<float> inPeak { 0 }, outPeak { 0 };
    ValueTree clip, other; bool isB = false;
    bool bypassed (int b) const { return raw[b][13]->load() > .5f; }
    void set (int b, const char* k, float v) { auto* q = state.getParameter (pid (b, k)); q->setValueNotifyingHost (q->convertTo0to1 (v)); }
    static constexpr int kFft = 4096;
    std::atomic<float> dynNow[kBands] {}, ring[kFft] {};
    std::atomic<int> ringPos { 0 };
    AudioProcessorValueTreeState state { *this, &undo, "PROQ4", layout() };
    Proc() : AudioProcessor (BusesProperties().withInput ("In", AudioChannelSet::stereo()).withOutput ("Out", AudioChannelSet::stereo())
                             .withInput ("Sidechain", AudioChannelSet::stereo(), false)) {
        for (int b = 0; b < kBands; ++b)
            for (int k = 0; k < 15; ++k) raw[b][k] = state.getRawParameterValue (pid (b, kKeys[k]));
    }
    mt::Params params (int b) const {
        auto v = [&] (int k) { return raw[b][k]->load(); };
        return { v (0) > .5f, v (1) > .5f, (int) v (2), (int) v (3), v (4), v (5), v (6), v (7), v (8), v (9), v (10), v (11), v (12), (int) v (14) };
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
            inPeak = jmax (inPeak.load(), FloatVectorOperations::findMaximum (l, n), -FloatVectorOperations::findMinimum (l, n));
            const int so = solo.load();
            if (so >= 0) {   // Solo: escucha la zona de la banda
                const auto q = params (so);
                const auto c = mt::Coefs::make (mt::BandPass, getSampleRate(), q.freq, 0, jmax (1.0, q.q));
                for (int i = 0; i < n; ++i) { l[i] = (float) soloF[0].tick (l[i], c); r[i] = (float) soloF[1].tick (r[i], c); }
            } else for (int b = 0; b < kBands; ++b) { auto q = params (b); q.on = q.on && ! bypassed (b); bands[b].process (l, r, kl, kr, n, q); }
            for (int i = 0; i < n; ++i) {
                const float g = out.getNextValue(); l[i] *= g; r[i] *= g;
                const int w = ringPos.load (std::memory_order_relaxed);
                ring[w].store (0.5f * (l[i] + r[i]), std::memory_order_relaxed);
                ringPos.store ((w + 1) % kFft, std::memory_order_relaxed);
            }
            outPeak = jmax (outPeak.load(), FloatVectorOperations::findMaximum (l, n), -FloatVectorOperations::findMinimum (l, n));
            for (int b = 0; b < kBands; ++b) dynNow[b].store ((float) bands[b].live, std::memory_order_relaxed);
        }
    }
    AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }
    const String getName() const override { return "ModeTrack EQ"; }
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
    mt::Band bands[kBands]; mt::Svf soloF[2];
    std::atomic<float>* raw[kBands][15];
    SmoothedValue<float> out;
};

const Colour kAmber (0xffffa800), kText (0xffe8e4de);
static Font bold (float h) { return Font (FontOptions (h, Font::bold)); }
static void panel (Graphics& g, Rectangle<float> a, bool lit = false) {
    g.setGradientFill (ColourGradient (Colour (0xff25201c), 0, a.getY(), Colour (0xff100e0d), 0, a.getBottom(), false));
    g.fillRoundedRectangle (a, 10); g.setColour (lit ? kAmber : Colour (0xff4a3420)); g.drawRoundedRectangle (a, 10, lit ? 2.0f : 1.2f);
}
struct Look : LookAndFeel_V4 {
    Look() {
        setColour (Slider::textBoxOutlineColourId, Colours::transparentBlack); setColour (Slider::textBoxBackgroundColourId, Colour (0xff0e0c0b));
        setColour (ComboBox::backgroundColourId, Colour (0xff161311)); setColour (ComboBox::outlineColourId, Colour (0xff4a3420));
        setColour (ComboBox::arrowColourId, kAmber); setColour (PopupMenu::highlightedBackgroundColourId, Colour (0xff7a4f00));
    }
    void drawButtonBackground (Graphics& g, Button& b, const Colour&, bool over, bool) override {
        panel (g, b.getLocalBounds().toFloat().reduced (1), b.getToggleState() || over);
    }
    void drawButtonText (Graphics& g, TextButton& b, bool, bool) override {
        g.setFont (bold (21)); g.setColour ((b.getToggleState() ? kAmber : kText).withAlpha (b.isEnabled() ? 1.0f : 0.35f));
        g.drawText (b.getButtonText(), b.getLocalBounds(), Justification::centred);
    }
    Font getComboBoxFont (ComboBox&) override { return bold (20); }
    Label* createSliderTextBox (Slider& sl) override { auto* l = LookAndFeel_V4::createSliderTextBox (sl); l->setFont (bold (21)); return l; }
    void drawRotarySlider (Graphics& g, int x, int y, int w, int h, float pos, float a0, float a1, Slider&) override {
        const Point<float> c (x + w / 2.0f, y + h / 2.0f);
        const float rad = jmin (w, h) / 2.0f - 4, a = a0 + pos * (a1 - a0);
        Path back, val; back.addCentredArc (c.x, c.y, rad, rad, 0, a0, a1, true); val.addCentredArc (c.x, c.y, rad, rad, 0, a0, a, true);
        g.setColour (Colour (0xff3a2a14)); g.strokePath (back, PathStrokeType (6));
        g.setColour (kAmber); g.strokePath (val, PathStrokeType (6));
        g.setGradientFill (ColourGradient (Colour (0xff55504c), c.x - rad, c.y - rad, Colour (0xff0c0b0a), c.x + rad * 0.6f, c.y + rad, false));
        g.fillEllipse (Rectangle<float> (2 * rad - 14, 2 * rad - 14).withCentre (c));
        g.setColour (Colours::white); g.drawLine (Line<float> (c.getPointOnCircumference (rad * 0.4f, a), c.getPointOnCircumference (rad - 12, a)), 4);
    }
};
struct TypeButton : Button {
    int type; String name;
    TypeButton (int t, String n) : Button (n), type (t), name (n) {}
    void paintButton (Graphics& g, bool over, bool) override {
        const bool on = getToggleState();
        panel (g, getLocalBounds().toFloat().reduced (1), on || over);
        Path p; p.startNewSubPath (16, 38);
        if (type == mt::Bell || type == mt::BandPass) { p.cubicTo (30, 38, 30, 16, 40, 16); p.cubicTo (50, 16, 50, 38, 64, 38); }
        else if (type == mt::LowShelf) { p.startNewSubPath (16, 20); p.cubicTo (40, 20, 40, 38, 64, 38); }
        else if (type == mt::HighShelf) { p.cubicTo (40, 38, 40, 20, 64, 20); }
        else if (type == mt::HighPass) { p.cubicTo (28, 18, 40, 18, 64, 18); }
        else if (type == mt::LowPass) { p.startNewSubPath (16, 18); p.cubicTo (40, 18, 52, 18, 64, 38); }
        else { p.startNewSubPath (16, 18); p.cubicTo (34, 18, 36, 40, 40, 40); p.cubicTo (44, 40, 46, 18, 64, 18); }
        g.setColour (on ? kAmber : kText); g.strokePath (p, PathStrokeType (3));
        g.setFont (bold (18)); g.drawFittedText (name, getLocalBounds().withTrimmedTop (48).reduced (4), Justification::centred, 2);
    }
};
struct DynPanel : Component {
    Slider sl[5]; Label lb[5]; ToggleButton on { "Dynamic EQ" };
    std::unique_ptr<AudioProcessorValueTreeState::SliderAttachment> at[5]; std::unique_ptr<AudioProcessorValueTreeState::ButtonAttachment> bt;
    DynPanel (Proc& p, int b) {
        const char* keys[] = { "thr", "range", "ratio", "att", "rel" }; const char* names[] = { "Threshold", "Range", "Ratio", "Attack", "Release" };
        addAndMakeVisible (on); bt = std::make_unique<AudioProcessorValueTreeState::ButtonAttachment> (p.state, pid (b, "dyn"), on);
        for (int i = 0; i < 5; ++i) {
            addAndMakeVisible (sl[i]); addAndMakeVisible (lb[i]); lb[i].setText (names[i], dontSendNotification);
            at[i] = std::make_unique<AudioProcessorValueTreeState::SliderAttachment> (p.state, pid (b, keys[i]), sl[i]);
        }
        setSize (340, 200);
    }
    void resized() override {
        on.setBounds (8, 4, 200, 28);
        for (int i = 0; i < 5; ++i) { lb[i].setBounds (8, 36 + i * 32, 90, 28); sl[i].setBounds (98, 36 + i * 32, 236, 28); }
    }
};

// Todo se dibuja en las coordenadas de la imagen de referencia (1672x941) y se escala.
class Canvas : public Component, private Timer {
public:
    explicit Canvas (Proc& pr) : p (pr) {
        setLookAndFeel (&look);
        auto place = [this] (Component& c, int x, int y, int w, int h) { addAndMakeVisible (c); c.setBounds (x, y, w, h); };
        place (preset, 530, 25, 340, 46); preset.addItemList ({ "Default", "Referencia", "Voz urbana clara", "808 limpio", "Master aire" }, 1);
        preset.setTextWhenNothingSelected ("Preset: Default"); preset.onChange = [this] { load (preset.getSelectedId()); };
        place (undoB, 896, 25, 50, 46); place (redoB, 948, 25, 50, 46); place (abB, 1041, 25, 101, 46);
        place (copyB, 1165, 25, 101, 46); place (pasteB, 1290, 25, 102, 46); place (gearB, 1570, 25, 66, 46);
        undoB.onClick = [this] { p.undo.undo(); }; redoB.onClick = [this] { p.undo.redo(); };
        copyB.onClick = [this] { p.clip = p.state.copyState(); };
        pasteB.onClick = [this] { if (p.clip.isValid()) p.state.replaceState (p.clip.createCopy()); };
        abB.onClick = [this] {
            auto now = p.state.copyState(); if (p.other.isValid()) p.state.replaceState (p.other.createCopy());
            p.other = now; p.isB = ! p.isB; abB.setButtonText (p.isB ? "B  |  a" : "A  |  b");
        };
        gearB.onClick = [this] { settings(); };
        const char* names[] = { "Bell", "Low Shelf", "High Shelf", "HPF", "LPF", "Notch", "Band Pass" };
        for (int i = 0; i < 7; ++i) {
            auto* t = types.add (new TypeButton (i, names[i])); place (*t, 40 + i * 99, 682, 82, 109);
            t->onClick = [this, i] { if (sel >= 0) p.set (sel, "type", (float) i); };
        }
        for (int i = 0; i < 3; ++i) {
            auto& k = knob[i]; k.setSliderStyle (Slider::RotaryHorizontalVerticalDrag); k.setTextBoxStyle (Slider::TextBoxBelow, false, 100, 34);
            place (k, 747 + i * 180, 662, 118, 148);
        }
        place (onB, 1287, 656, 133, 44); place (soloB, 1287, 710, 133, 44); place (removeB, 1287, 764, 133, 44);
        onB.onClick = [this] { if (sel >= 0) p.set (sel, "byp", p.bypassed (sel) ? 0.f : 1.f); };
        soloB.onClick = [this] { p.solo = p.solo.load() >= 0 ? -1 : sel; };
        removeB.onClick = [this] { if (sel >= 0) { p.set (sel, "on", 0); select (-1); } };
        place (zoomOut, 36, 845, 48, 48); place (zoom, 92, 852, 246, 36); place (zoomIn, 346, 845, 48, 48);
        zoom.setSliderStyle (Slider::LinearHorizontal); zoom.setTextBoxStyle (Slider::NoTextBox, true, 0, 0);
        zoom.setRange (0.5, 2.0); zoom.setValue (1.0); zoom.setColour (Slider::thumbColourId, kAmber); zoom.setColour (Slider::trackColourId, Colour (0xffb87400));
        zoomOut.onClick = [this] { zoom.setValue (zoom.getValue() - 0.25); }; zoomIn.onClick = [this] { zoom.setValue (zoom.getValue() + 0.25); };
        place (slope, 802, 842, 166, 46); slope.addItemList ({ "12 dB/Oct", "24 dB/Oct", "36 dB/Oct", "48 dB/Oct" }, 1);
        setSize (1672, 941); bind(); startTimerHz (30);
    }
    ~Canvas() override { p.solo = -1; setLookAndFeel (nullptr); }
    void paint (Graphics& g) override {
        g.fillAll (Colour (0xff0b0a09));
        panel (g, { 6, 4, 1660, 902 }); panel (g, { 14, 94, 1474, 534 }); panel (g, { 1496, 108, 164, 516 });
        panel (g, { 18, 640, 1422, 180 }); panel (g, { 20, 646, 678, 162 });
        logo (g, 34, 24, 1.0f); g.setFont (bold (37)); g.setColour (kText); g.drawText ("ModeTrack", 130, 22, 220, 54, Justification::left);
        g.setColour (kAmber); g.drawText ("EQ", 356, 22, 70, 54, Justification::left);
        logo (g, 1430, 854, 0.65f); g.setColour (kText); g.setFont (bold (27)); g.drawText ("ModeTrack", 1488, 852, 160, 36, Justification::left);
        g.setColour (kAmber); g.setFont (bold (21)); g.drawText ("Filter Type", 40, 648, 160, 28, Justification::left);
        g.setColour (kText); for (int i = 0; i < 3; ++i) g.drawText (i == 0 ? "Freq" : i == 1 ? "Gain" : "Q", 747 + i * 180, 634, 118, 26, Justification::centred);
        meters (g); graph (g);
    }
    void mouseDown (const MouseEvent& e) override {
        if (! area.contains (e.position)) return;
        p.undo.beginNewTransaction(); const int hit = find (e.position); select (hit);
        if (hit < 0) return;
        if (e.mods.isPopupMenu()) { settings(); return; }
        drag = hit; gesture (true);
    }
    void mouseDrag (const MouseEvent& e) override {
        if (drag < 0) return;
        p.set (drag, "freq", freq (e.position.x));
        if (hasGain (p.params (drag).type)) p.set (drag, "gain", gainAt (e.position.y));
    }
    void mouseUp (const MouseEvent&) override { if (drag >= 0) gesture (false); drag = -1; }
    void mouseDoubleClick (const MouseEvent& e) override {
        if (! area.contains (e.position) || find (e.position) >= 0) return;
        for (int b = 0; b < kBands; ++b) if (! p.params (b).on) {
            add (b, mt::Bell, freq (e.position.x), gainAt (e.position.y), 1.2f); select (b); return; }
    }
    void mouseWheelMove (const MouseEvent&, const MouseWheelDetails& w) override {
        if (sel >= 0) p.set (sel, "q", jlimit (0.1f, 30.0f, (float) (p.params (sel).q * std::pow (2.0, w.deltaY))));
    }
private:
    Proc& p; Look look; int sel = -1, drag = -1; bool analyser = true;
    const Rectangle<float> area { 114, 100, 1358, 486 };
    OwnedArray<TypeButton> types; Slider knob[3], zoom; ComboBox preset, slope;
    TextButton undoB { "<" }, redoB { ">" }, abB { "A  |  b" }, copyB { "Copy" }, pasteB { "Paste" }, gearB { "..." },
               onB { "Enabled" }, soloB { "Solo" }, removeB { "Remove" }, zoomOut { "-" }, zoomIn { "+" };
    std::unique_ptr<AudioProcessorValueTreeState::SliderAttachment> at[3];
    std::unique_ptr<AudioProcessorValueTreeState::ComboBoxAttachment> slopeAt;
    std::vector<float> level = std::vector<float> (Proc::kFft / 2, -100.0f);
    float inDb = -60, outDb = -60;
    static constexpr float tf[] { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
    static constexpr float tx[] { 117, 308, 458, 612, 793, 926, 1045, 1193, 1320, 1453 };
    static float map (float v, const float* a, const float* b) { int i = 0; while (i < 8 && v > a[i + 1]) ++i; return b[i] + (v - a[i]) * (b[i + 1] - b[i]) / (a[i + 1] - a[i]); }
    static float x (float f) { float l[10]; for (int i = 0; i < 10; ++i) l[i] = std::log (tf[i]); return map (std::log (f), l, tx); }
    static float freq (float px) { float l[10]; for (int i = 0; i < 10; ++i) l[i] = std::log (tf[i]); return jlimit (20.0f, 20000.0f, std::exp (map (px, tx, l))); }
    float scale() const { return 16.6f * (float) zoom.getValue(); }
    float y (float db) const { return 363 - db * scale(); }
    float gainAt (float py) const { return (float) jlimit (-24, 24, roundToInt ((363 - py) / scale())); }   // pasos de 1 dB
    static bool hasGain (int t) { return t <= mt::HighShelf || t == mt::Tilt; }
    static Colour colour (int b) { const uint32 c[] { 0xffffae00, 0xff2f8bff, 0xffb44cf0, 0xff4cd63a, 0xffff4d6a, 0xff22d3c5 }; return Colour (c[b % 6]); }
    Point<float> point (int b) const { auto q = p.params (b); return { x ((float) q.freq), y (hasGain (q.type) ? (float) q.gain : 0.0f) }; }
    int find (Point<float> at_) const { for (int b = kBands; --b >= 0;) if (p.params (b).on && point (b).getDistanceFrom (at_) < 24) return b; return -1; }
    void gesture (bool begin) { for (auto k : { "freq", "gain" }) { auto* q = p.state.getParameter (pid (drag, k)); if (begin) q->beginChangeGesture(); else q->endChangeGesture(); } }
    void add (int b, int type, float f, float gain, float q) {
        p.set (b, "type", (float) type); p.set (b, "freq", f); p.set (b, "gain", gain); p.set (b, "q", q);
        p.set (b, "byp", 0); p.set (b, "dyn", 0); p.set (b, "chan", 0); p.set (b, "slope", 0); p.set (b, "on", 1);
    }
    void load (int id) {
        if (id == 0) return;
        p.undo.beginNewTransaction(); select (-1); for (int b = 0; b < kBands; ++b) p.set (b, "on", 0);
        if (id == 2) { add (0, mt::HighPass, 56, 0, 0.707f); add (1, mt::Bell, 500, 6, 1.2f); add (2, mt::Bell, 1500, -6, 2); add (3, mt::Bell, 11000, 5, 0.7f); }
        if (id == 3) { add (0, mt::HighPass, 90, 0, 0.707f); add (1, mt::Bell, 300, -3, 1.4f); add (2, mt::Bell, 3500, 2, 1); add (3, mt::HighShelf, 10000, 3, 0.707f); }
        if (id == 4) { add (0, mt::HighPass, 28, 0, 0.707f); add (1, mt::Bell, 55, 2, 1.2f); add (2, mt::Bell, 250, -3, 1.4f); }
        if (id == 5) { add (0, mt::LowShelf, 100, 1, 0.707f); add (1, mt::HighShelf, 12000, 2, 0.707f); }
    }
    void select (int b) { if (b != sel) p.solo = -1; sel = b; bind(); }
    void bind() {
        for (auto& a : at) a.reset(); slopeAt.reset();
        if (sel >= 0) {
            const char* k[] { "freq", "gain", "q" };
            for (int i = 0; i < 3; ++i) at[i] = std::make_unique<AudioProcessorValueTreeState::SliderAttachment> (p.state, pid (sel, k[i]), knob[i]);
            slopeAt = std::make_unique<AudioProcessorValueTreeState::ComboBoxAttachment> (p.state, pid (sel, "slope"), slope);
            knob[0].textFromValueFunction = [] (double v) { return v < 1000 ? String (roundToInt (v)) + " Hz" : String (v / 1000, 2) + " kHz"; };
            knob[1].textFromValueFunction = [] (double v) { return db (v); };
            knob[2].textFromValueFunction = [] (double v) { return String (v, 2); };
            for (auto& k2 : knob) k2.updateText();
        }
    }
    static String db (double v) {
        const double r = std::round (v * 10) / 10;
        return (r > 0 ? "+" : "") + (r == std::floor (r) ? String ((int) r) : String (r, 1)) + " dB";
    }
    void settings() {
        PopupMenu m, ch; const int b = sel;
        for (int i = 0; i < kChans.size(); ++i) ch.addItem (10 + i, kChans[i], true, b >= 0 && p.params (b).chan == i);
        m.addItem (1, "Analizador", true, analyser);
        m.addItem (2, "Dynamic EQ de la banda...", b >= 0 && hasGain (p.params (b).type));
        m.addSubMenu ("Canal de la banda", ch, b >= 0);
        m.showMenuAsync (PopupMenu::Options(), [safe = SafePointer<Canvas> (this), b] (int res) {
            if (safe == nullptr) return;
            if (res == 1) safe->analyser = ! safe->analyser;
            if (res >= 10) safe->p.set (b, "chan", (float) (res - 10));
            if (res == 2) if (auto* top = safe->getParentComponent())
                CallOutBox::launchAsynchronously (std::make_unique<DynPanel> (safe->p, b), top->getLocalBounds().reduced (top->getWidth() / 2 - 1, top->getHeight() / 2 - 1), top);
        });
    }
    static void logo (Graphics& g, float px, float py, float k) {
        Path m; m.startNewSubPath (0, 46); m.lineTo (24, 0); m.lineTo (38, 22); m.lineTo (52, 0); m.lineTo (76, 46);
        m.lineTo (58, 46); m.lineTo (50, 28); m.lineTo (38, 46); m.lineTo (26, 28); m.lineTo (18, 46); m.closeSubPath();
        g.setColour (kAmber); g.fillPath (m, AffineTransform::scale (k).translated (px, py));
    }
    void meters (Graphics& g) {
        g.setFont (bold (19)); g.setColour (kAmber); g.drawText ("IN", 1548, 122, 34, 26, Justification::centred);
        g.setColour (kText); g.drawText ("OUT", 1592, 122, 50, 26, Justification::centred);
        for (int d = 0; d >= -30; d -= 6) g.drawText (String (d), 1500, 155 - d * 12, 34, 20, Justification::right);
        for (int m = 0; m < 2; ++m) for (int i = 0; i < 36; ++i) {
            const float d = -(float) i;
            g.setColour (d <= (m == 0 ? inDb : outDb) ? (i == 0 ? Colours::red : kAmber) : Colour (0xff33240c));
            g.fillRect (1552.0f + m * 52, 162.0f + i * 12, 30.0f, 8.0f);
        }
    }
    void graph (Graphics& g) {
        const double sr = p.getSampleRate() > 0 ? p.getSampleRate() : 48000.0;
        g.setFont (bold (17));
        for (int i = 0; i < 10; ++i) {
            g.setColour (Colour (0x22ffffff)); g.drawVerticalLine ((int) tx[i], 100, 586);
            g.setColour (kText); g.drawText (i < 5 ? String ((int) tf[i]) : String ((int) tf[i] / 1000) + "k", (int) tx[i] - 30, 594, 60, 22, Justification::centred);
        }
        for (int d = -24; d <= 24; d += 6) { if (y ((float) d) < 110 || y ((float) d) > 580) continue;
            g.setColour (Colour (d == 0 ? 0xaaffffff : 0x22ffffff)); g.drawHorizontalLine ((int) y ((float) d), 114, 1472);
            g.setColour (kText); g.drawText ((d > 0 ? "+" : "") + String (d) + " dB", 22, (int) y ((float) d) - 11, 66, 22, Justification::right); }
        Graphics::ScopedSaveState save (g); g.reduceClipRegion (area.toNearestInt());
        if (analyser) {
            g.setColour (Colour (0x38c8c8c8));
            for (float px = 116; px < 1470; px += 5) {
                const float f = freq (px), f2 = freq (px + 5);
                const int a = jlimit (1, Proc::kFft / 2 - 1, (int) (f * Proc::kFft / sr)), z = jlimit (a, Proc::kFft / 2 - 1, (int) (f2 * Proc::kFft / sr));
                const float v = *std::max_element (level.begin() + a, level.begin() + z + 1);
                g.fillRect (px, 586 - jmax (0.0f, (v + 90) * 3.2f), 3.0f, jmax (0.0f, (v + 90) * 3.2f));
            }
        }
        std::vector<mt::Coefs> all;
        auto path = [&] (const std::vector<mt::Coefs>& cs) {
            Path pt;
            for (float px = 114; px <= 1474; px += 3) {
                double d = 0; for (auto& c : cs) d += c.magnitudeDb (sr, freq (px));
                const float py = y ((float) jlimit (-60.0, 40.0, d));
                if (px == 114) pt.startNewSubPath (px, py); else pt.lineTo (px, py);
            }
            return pt;
        };
        for (int b = 0; b < kBands; ++b) {
            auto q = p.params (b); if (! q.on || p.bypassed (b)) continue;
            std::vector<mt::Coefs> own; const int ns = mt::stages (q.type, q.slope);
            for (int s = 0; s < ns; ++s) own.push_back (mt::Coefs::make (q.type, sr, q.freq, q.gain + p.dynNow[b].load(), mt::stageQ (q.q, s, ns)));
            all.insert (all.end(), own.begin(), own.end());
            Path c = path (own); g.setColour (colour (b)); g.strokePath (c, PathStrokeType (3));
            c.lineTo (1474, y (0)); c.lineTo (114, y (0)); c.closeSubPath(); g.setColour (colour (b).withAlpha (0.22f)); g.fillPath (c);
        }
        g.setColour (Colours::white.withAlpha (0.55f)); g.strokePath (path (all), PathStrokeType (1.5f));
        for (int b = 0; b < kBands; ++b) {
            if (! p.params (b).on) continue;
            const auto at_ = point (b); const auto c = colour (b).withAlpha (p.bypassed (b) ? 0.35f : 1.0f);
            g.setColour (c.withMultipliedAlpha (0.3f)); g.fillEllipse (Rectangle<float> (50, 50).withCentre (at_));
            g.setColour (c); g.fillEllipse (Rectangle<float> (32, 32).withCentre (at_));
            g.setColour (b == sel ? Colours::white : c.brighter()); g.drawEllipse (Rectangle<float> (32, 32).withCentre (at_), 3.5f);
        }
        if (sel >= 0) {
            auto q = p.params (sel); const auto at_ = point (sel);
            auto box = Rectangle<float> (280, 46).withCentre ({ jlimit (260.0f, 1320.0f, at_.x + 130), jmax (130.0f, at_.y - 70) });
            panel (g, box); g.setColour (kText); g.setFont (bold (19));
            g.drawText (String (roundToInt (q.freq)) + " Hz    " + (hasGain (q.type) ? db (q.gain) + "    " : String()) + "Q: " + String (q.q, 2), box, Justification::centred);
        }
    }
    void analyse() {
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
        for (int i = 0; i < N / 2; ++i) level[i] = jmax (Decibels::gainToDecibels (std::abs (a[i]) * 4.0f / N, -100.0f), level[i] - 2.0f);
    }
    void timerCallback() override {
        analyse();
        inDb = jmax (Decibels::gainToDecibels (p.inPeak.exchange (0), -60.0f), inDb - 1.5f);
        outDb = jmax (Decibels::gainToDecibels (p.outPeak.exchange (0), -60.0f), outDb - 1.5f);
        if (sel >= 0 && ! p.params (sel).on) select (-1);
        const bool has = sel >= 0; const auto q = p.params (has ? sel : 0);
        for (auto* t : types) { t->setEnabled (has); t->setToggleState (has && q.type == t->type, dontSendNotification); }
        for (int i = 0; i < 3; ++i) knob[i].setEnabled (has && (i != 1 || hasGain (q.type)));
        onB.setEnabled (has); soloB.setEnabled (has); removeB.setEnabled (has);
        onB.setToggleState (has && ! p.bypassed (sel), dontSendNotification); soloB.setToggleState (p.solo.load() >= 0, dontSendNotification);
        slope.setEnabled (has && (q.type == mt::HighPass || q.type == mt::LowPass));
        pasteB.setEnabled (p.clip.isValid()); undoB.setEnabled (p.undo.canUndo()); redoB.setEnabled (p.undo.canRedo());
        repaint();
    }
};
class Editor : public AudioProcessorEditor {
public:
    explicit Editor (Proc& pr) : AudioProcessorEditor (pr), p (pr), canvas (pr) {
        addAndMakeVisible (canvas); setResizable (true, true); setResizeLimits (836, 470, 2508, 1412);
        getConstrainer()->setFixedAspectRatio (1672.0 / 941.0);
        const int w = (int) p.state.state.getProperty ("w", 1170); setSize (w, roundToInt (w * 941.0 / 1672.0));
    }
    void resized() override { canvas.setTransform (AffineTransform::scale (getWidth() / 1672.0f)); p.state.state.setProperty ("w", getWidth(), nullptr); }
private:
    Proc& p; Canvas canvas;
};
AudioProcessorEditor* Proc::createEditor() { return new Editor (*this); }
AudioProcessor* JUCE_CALLTYPE createPluginFilter() { return new Proc(); }
