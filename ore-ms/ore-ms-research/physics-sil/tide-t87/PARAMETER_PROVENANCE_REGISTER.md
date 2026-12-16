# Parameter provenance

[parameters.json](parameters.json) is the authoritative machine-readable
register. Keys encode units. Nominal model choices and uncertainty or
applicability fields are stored beside their sources.

| Group | Provenance | Scope |
| --- | --- | --- |
| `rgb`, `lwir` | Exact reference camera model sources and operating conditions | Manufacturer specifications and EMVA/NETD limits. Model identity applies to this SIL configuration. |
| `rgb_model`, `lwir_model` | Fixed illustrative response, operating point and code window | Spectral shapes and transfer curves remain approximate. |
| `fog` | Published water optical constants, illustrative particle distribution and real M08 frozen burden replay | Scenario sensitivity. No identified conversion from forecast burden to optical depth. |
| `fixture` | Authored geometry, surface and quadrature constants | Known for the synthetic fixture. |

The [water CSV](water.csv) is an unmodified numeric subset (0.4–14 µm) of the
CC0 Hale table distributed by refractiveindex.info. Original YAML SHA-256
`df1af6b4352c3378cf81b149ac2280de30d80e2941d147786d5e7cd5044a8847`.
The subset hash is verified at runtime. Planck constants use SciPy's SI
constants with the wavelength conversion in the [operator](observation.py).
The [full T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md)
remains the physical calibration specification for deferred M12 HIL.
