# ModeTrack Pro-Q4 — Fase 1

## Compilar (CMake 3.22+; Visual Studio 2022 en Windows, Xcode en macOS)
    cmake -B build
    cmake --build build --config Release
Los binarios quedan en build/ProQ4_artefacts/Release/.

## Uso
Doble clic: nueva banda. Arrastrar: frecuencia y ganancia. Rueda: Q.
Clic derecho: tipo, canal (Stereo/L/R/Mid/Side), Dynamic EQ, duplicar, eliminar. Ctrl/Cmd+Z: deshacer.
Range negativo recorta; positivo realza. El sidechain externo, si se conecta, alimenta la detección.

## Módulos
- Source/Dsp.h: filtros SVF, suavizado y dinámica. Prueba: g++ -std=c++17 Tests/test.cpp -o t && ./t
- Source/Plugin.cpp: parámetros, procesador e interfaz.

## Pendiente
Analizador, Spectral Dynamics, EQ Match, Linear/Natural Phase, oversampling, pendientes HP/LP (ahora 12 dB/oct),
Flat Tilt, presets, Auto Gain, Input Gain, Solo, A/B, Copy/Paste, MIDI Learn, selección múltiple, AAX,
suavizado al cambiar de tipo de filtro. La curva no muestra aún la reducción dinámica en vivo.
