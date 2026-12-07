# Reporte de Verificación y Validación (EIP + Sistema Terrestre)

- **Fecha de generación:** `2026-12-06T15:46:07`
- **Resultado global:** **PASS** (`8/8` pruebas aprobadas)
- **Comando ejecutado:** `pytest -v src/sar_drone_sim/test/test_usar_verification.py`

## 1. Resultados de la Suite Automatizada (EIP)

| Prueba | Estado |
| :--- | :---: |
| `test_wgs84_geodesy_cu_unam` | **PASSED** |
| `test_r3_classification_human_vs_animal_and_hazards` | **PASSED** |
| `test_mop08_johnson_pixels_at_10m` | **PASSED** |
| `test_r5_double_confirmation_rules` | **PASSED** |
| `test_nom107_geofence` | **PASSED** |
| `test_thermal_detector_pipeline_r3_r5_r8_r20` | **PASSED** |
| `test_flight_manager_failsafes_redundancy_and_ground_energy` | **PASSED** |
| `test_sdf_models_and_4_collapse_patterns` | **PASSED** |

## 2. Matriz de Alcance del Gemelo Digital (Fase A / TRL 3)

| ID / Norma | Capacidad / Requerimiento | Alcance en Gemelo | Estado V&V |
| :--- | :--- | :--- | :--- |
| `R1 / C02, C16` | Deteccion termica offline consciente/inconsciente | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R3` | Distincion humano vs. animal/fuego/vehiculo | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R4 / MOP-10` | Geolocalizacion 3D y WGS84 <= 5 m | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R5 / C18 / MOP-07` | Confirmacion estricta desde 2 vistas (>=45 deg o >=5 m dZ) | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R7 / C07, C08` | Operacion remota FPV + 2da pantalla Observador | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R8 / MOP-11, MOP-12` | Registro completo con senal, tiempo y respaldo SD | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R9 / C19` | Escenario con 4 patrones: Panque, En V, Inclinado, Voladizo | En alcance (Gemelo) | **VERIFICADO (SDF/HUD)** |
| `R13 / R21 / R29 / GS-03` | Energia terrestre >= 4 h + rotacion de baterias 24 h | En alcance (Modelo) | **VERIFICADO (Modelo)** |
| `R18 / R10` | Indicacion POSITIVO/NEGATIVO, confianza y tiempo de inspeccion | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `R20 / MOP-13` | Cola offline y envio con ACK al Puesto de Comando <= 60 s | En alcance (Sim. local) | **VERIFICADO (SiL)** |
| `R25 / ENT-03 / NOM-107` | Redundancia PRIMARY->BACKUP->LOST, RTH, Kill Switch y Geocerca | En alcance (Gemelo) | **VERIFICADO (SiL)** |
| `EIP Etapa 1` | Masa Micro <= 2 kg y relacion Empuje/Peso >= 2.0 | En alcance (SDF) | **VERIFICADO (Modelo)** |
| `R6, R11` | Deteccion bajo concreto / profundidad en escombro | Fuera de alcance del prototipo | **NO APLICA (MCR)** |
| `R16, R17, R22, R23, R32` | Ruido dB(A), temp. superficial, caida/vibracion, camara climatica, polvo | Fuera de alcance del Gemelo | **PENDIENTE FASE D (Hardware)** |
| `R12, R15, R19, R27` | Despliegue fisico, transporte 2 personas, curso NIST, cambio modular | Fuera de alcance del Gemelo | **PENDIENTE FASE D (Campo)** |
| `R33, R34, R35, R36` | Login PIN/cifrado produccion y tramites CRT/AFAC/INEGI | Fuera de alcance del Gemelo | **PENDIENTE FASE C/D** |

## 3. Salida Completa de Pytest

```text
============================= test session starts ==============================
platform linux -- Python 3.12.3, pytest-7.4.4, pluggy-1.4.0 -- /usr/bin/python3
cachedir: .pytest_cache
hypothesis profile 'default' -> database=DirectoryBasedExampleDatabase(PosixPath('/home/gomezluis2907/usar_drone_ws/.hypothesis/examples'))
rootdir: /home/gomezluis2907/usar_drone_ws/src/sar_drone_sim
plugins: launch-testing-3.4.12, ament-lint-0.17.5, launch-testing-ros-0.26.13, ament-flake8-0.17.5, ament-copyright-0.17.5, ament-pep257-0.17.5, ament-xmllint-0.17.5, arraydiff-0.6.1, remotedata-0.4.1, mock-3.12.0, astropy-header-0.2.2, astropy-0.11.0, hypothesis-6.98.15, filter-subpackage-0.2.0, cov-4.1.0, colcon-core-0.21.3, doctestplus-1.2.0
collecting ... collected 8 items

src/sar_drone_sim/test/test_usar_verification.py::test_wgs84_geodesy_cu_unam PASSED [ 12%]
src/sar_drone_sim/test/test_usar_verification.py::test_r3_classification_human_vs_animal_and_hazards PASSED [ 25%]
src/sar_drone_sim/test/test_usar_verification.py::test_mop08_johnson_pixels_at_10m PASSED [ 37%]
src/sar_drone_sim/test/test_usar_verification.py::test_r5_double_confirmation_rules PASSED [ 50%]
src/sar_drone_sim/test/test_usar_verification.py::test_nom107_geofence PASSED [ 62%]
src/sar_drone_sim/test/test_usar_verification.py::test_thermal_detector_pipeline_r3_r5_r8_r20 PASSED [ 75%]
src/sar_drone_sim/test/test_usar_verification.py::test_flight_manager_failsafes_redundancy_and_ground_energy PASSED [ 87%]
src/sar_drone_sim/test/test_usar_verification.py::test_sdf_models_and_4_collapse_patterns PASSED [100%]

============================== 8 passed in 0.80s ===============================
```
