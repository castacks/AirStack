# RGB and LWIR reference cameras

These reference configurations use camera families present in project
documentation. Exact hardware and modes remain unbound for the accepted
SmokeRoom pair. MACThermal's documented camera context varies by dataset and
does not resolve the T86 radiometric provenance. [Project camera notes](../../../docs/research/sensor-transfer-readiness-2026-11-14.md) · [T86 fields](../tide-t86/MEASUREMENT_FIELD_REGISTER.md)

| Field | RGB | LWIR |
| --- | --- | --- |
| Reference model | Teledyne FLIR Blackfly S BFS-U3-51S5C, color IMX250 | Teledyne FLIR Boson+ industrial 22640A018-6IARX, radiometric |
| Grid and optics | Native 2448 × 2048, 3.45 µm pixels. C-mount FOV depends on lens. T87 assumes matched 18° horizontal FOV, corresponding to a nominal 26.66 mm RGB focal length. | Native 640 × 512, 12 µm pixels, 18° horizontal lens, nominal f/1.0. T87 samples a common cropped grid directly from simulated rays. |
| Spectral anchor | EMVA point QE 44.94%, 56.50%, 46.57% at 630, 525, 470 nm respectively. Model uses rectangular bands centered near those anchors. | Specified 8–14 µm band. Flat response approximates the unavailable end-to-end spectral curve. |
| Exposure and mode | Global shutter, 6 µs–30 s exposure and 0–47.9943 dB gain ranges. Simulation uses 4 ms, fixed unity relative gain and linear signal. | 60 Hz default, 30 Hz selectable. Integration and delivery timing require separate qualification. Simulated samples use an authored clock. |
| Noise and rails | 2.45 e⁻ RMS temporal dark noise, 11,071 e⁻ saturation, 71.50 dB dynamic range in documented mode. Shot noise uses Poisson electron counts. Linear 12-bit quantization. | Industrial f/1.0 NETD limit 20 mK per engineering Table 13, high gain at 20 °C core, 30 °C scene, free running, no averaging. Optics factor yields a 22.47 mK local modeling scale. |
| Output | Manufacturer supports 12-bit Bayer. T87 represents ideal co-sited channels and omits Bayer interpolation, gamma, color correction and automatic settings. | Manufacturer supports radiometric modes and AGC display. Page lists upper scene limits of 150 °C high gain and 350 °C low gain, with accuracy dependent on operating conditions. T87 uses a fixed 14-bit band-radiance window, with clipping independent of the device rails. |

Blackfly S specifications and EMVA measurements use the color column at 12-bit
ADC where applicable. Boson+ NETD uses the manufacturer's lens correction and
the derivative at 303.15 K. The local temporal noise estimate carries no absolute
temperature-accuracy interpretation. Firmware imagery, NUC residuals, AGC and
native integration behavior remain outside the simulated response. [Blackfly
specifications](https://softwareservices.flir.com/BFS-U3-51S5/latest/Model/spec.html) ·
[Blackfly EMVA](https://softwareservices.flir.com/BFS-U3-51S5/latest/EMVA/EMVA.html) ·
[Boson+ model specifications](https://www.oem.flir.com/en-150/products/boson-plus/?model=22640A018-6IARX) ·
[Boson+ engineering datasheet, §§6.2, 7.7 and Tables 11/13](https://tesscorn-thermalimaging.com/wp-content/uploads/2024/08/Boson-Plus-Engineering-Datasheet-Rev100.pdf)
