# Scientific reference catalog

| ID | Primary source | Use and extent |
|---|---|---|
| REF-01 | [NIST IR 7203, terminology and radiometric calibration](https://nvlpubs.nist.gov/nistpubs/Legacy/IR/nistir7203.pdf) | Spectral radiance and distinction from exitance, consulted equation definitions. |
| REF-02 | [NIST CODATA](https://www.nist.gov/programs-projects/codata-values-fundamental-physical-constants) | SI constant provenance for E3. |
| REF-03 | [NIST SP 250-43, Radiance temperature calibrations](https://nvlpubs.nist.gov/nistpubs/Legacy/SP/nistspecialpublication250-43.pdf) | Planck law and wavelength-unit cross-check, consulted equation excerpt. |
| REF-04 | [Nayar and Narasimhan, Vision in Bad Weather](https://cave.cs.columbia.edu/old/publications/pdfs/Nayar_ICCV99.pdf) | Direct attenuation and airlight derivation, consulted atmospheric scattering discussion. |
| REF-05 | [Narasimhan and Nayar, Vision and the Atmosphere](https://publications.ri.cmu.edu/vision-and-the-atmosphere) | Background on haze and chromatic effects, publication abstract only. |
| REF-06 | [libRadtran user guide](https://www.libradtran.org/doc/libRadtran.pdf) | Follow-on atmospheric transfer candidate. Software validation and model reproduction pending. |
| REF-07 | [Hale and Querry, liquid water optical constants](https://doi.org/10.1364/AO.12.000555) | T87 uses the 25 °C index data subset and interpolates the two index components separately. |
| REF-08 | [Deirmendjian, water droplet scattering in visible and infrared](https://doi.org/10.1364/AO.3.000187) | T87 uses the abstract's dependence on droplet size and absorption to motivate a scenario sweep. No author results reproduced. |

T87 camera and scenario values are indexed in the [parameter register](physics-sil/tide-t87/PARAMETER_PROVENANCE_REGISTER.md).

The cited laws and concepts are implemented as a slab and idealized sensor baseline. The supplied parameters belong to a synthetic configuration. No author system, camera calibration or measured aerosol profile was reproduced.
