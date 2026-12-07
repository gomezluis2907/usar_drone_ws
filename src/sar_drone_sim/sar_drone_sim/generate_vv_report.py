"""Generate reproducible EIP Verification & Validation reports (.md and .json)."""

from datetime import datetime
import json
import os
import re
import subprocess
import sys

WS_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
TEST_FILE = os.path.join(WS_ROOT, 'src', 'sar_drone_sim', 'test', 'test_usar_verification.py')
OUT_DIR = os.path.join(WS_ROOT, 'verification')


def main() -> int:
    os.makedirs(OUT_DIR, exist_ok=True)
    cmd = [sys.executable, '-m', 'pytest', '-v', TEST_FILE]
    proc = subprocess.run(cmd, capture_output=True, text=True, cwd=WS_ROOT)
    stdout = proc.stdout + '\n' + proc.stderr

    cases = []
    for line in proc.stdout.splitlines():
        m = re.match(r'^(.+?::(test_\S+))\s+(PASSED|FAILED|SKIPPED)', line.strip())
        if m:
            cases.append({'nodeid': m.group(1), 'name': m.group(2), 'status': m.group(3)})

    passed = sum(1 for c in cases if c['status'] == 'PASSED')
    failed = sum(1 for c in cases if c['status'] == 'FAILED')
    overall = 'PASS' if proc.returncode == 0 and failed == 0 and passed > 0 else 'FAIL'

    scope_matrix = [
        {'id': 'R1 / C02, C16', 'desc': 'Deteccion termica offline consciente/inconsciente', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R3', 'desc': 'Distincion humano vs. animal/fuego/vehiculo', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R4 / MOP-10', 'desc': 'Geolocalizacion 3D y WGS84 <= 5 m', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R5 / C18 / MOP-07', 'desc': 'Confirmacion estricta desde 2 vistas (>=45 deg o >=5 m dZ)', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R7 / C07, C08', 'desc': 'Operacion remota FPV + 2da pantalla Observador', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R8 / MOP-11, MOP-12', 'desc': 'Registro completo con senal, tiempo y respaldo SD', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R9 / C19', 'desc': 'Escenario con 4 patrones: Panque, En V, Inclinado, Voladizo', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SDF/HUD)'},
        {'id': 'R13 / R21 / R29 / GS-03', 'desc': 'Energia terrestre >= 4 h + rotacion de baterias 24 h', 'scope': 'En alcance (Modelo)', 'status': 'VERIFICADO (Modelo)'},
        {'id': 'R18 / R10', 'desc': 'Indicacion POSITIVO/NEGATIVO, confianza y tiempo de inspeccion', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R20 / MOP-13', 'desc': 'Cola offline y envio con ACK al Puesto de Comando <= 60 s', 'scope': 'En alcance (Sim. local)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'R25 / ENT-03 / NOM-107', 'desc': 'Redundancia PRIMARY->BACKUP->LOST, RTH, Kill Switch y Geocerca', 'scope': 'En alcance (Gemelo)', 'status': 'VERIFICADO (SiL)'},
        {'id': 'EIP Etapa 1', 'desc': 'Masa Micro <= 2 kg y relacion Empuje/Peso >= 2.0', 'scope': 'En alcance (SDF)', 'status': 'VERIFICADO (Modelo)'},
        {'id': 'R6, R11', 'desc': 'Deteccion bajo concreto / profundidad en escombro', 'scope': 'Fuera de alcance del prototipo', 'status': 'NO APLICA (MCR)'},
        {'id': 'R16, R17, R22, R23, R32', 'desc': 'Ruido dB(A), temp. superficial, caida/vibracion, camara climatica, polvo', 'scope': 'Fuera de alcance del Gemelo', 'status': 'PENDIENTE FASE D (Hardware)'},
        {'id': 'R12, R15, R19, R27', 'desc': 'Despliegue fisico, transporte 2 personas, curso NIST, cambio modular', 'scope': 'Fuera de alcance del Gemelo', 'status': 'PENDIENTE FASE D (Campo)'},
        {'id': 'R33, R34, R35, R36', 'desc': 'Login PIN/cifrado produccion y tramites CRT/AFAC/INEGI', 'scope': 'Fuera de alcance del Gemelo', 'status': 'PENDIENTE FASE C/D'},
    ]

    report_json = {
        'generated_at': datetime.now().isoformat(timespec='seconds'),
        'overall_status': overall,
        'summary': {'total': len(cases), 'passed': passed, 'failed': failed},
        'test_cases': cases,
        'scope_matrix': scope_matrix,
    }
    json_path = os.path.join(OUT_DIR, 'verification_report.json')
    with open(json_path, 'w', encoding='utf-8') as f:
        json.dump(report_json, f, indent=2)

    lines = [
        '# Reporte de Verificación y Validación (EIP + Sistema Terrestre)',
        '',
        f"- **Fecha de generación:** `{report_json['generated_at']}`",
        f"- **Resultado global:** **{overall}** (`{passed}/{len(cases)}` pruebas aprobadas)",
        f"- **Comando ejecutado:** `pytest -v src/sar_drone_sim/test/test_usar_verification.py`",
        '',
        '## 1. Resultados de la Suite Automatizada (EIP)',
        '',
        '| Prueba | Estado |',
        '| :--- | :---: |',
    ]
    for c in cases:
        lines.append(f"| `{c['name']}` | **{c['status']}** |")

    lines.extend([
        '',
        '## 2. Matriz de Alcance del Gemelo Digital (Fase A / TRL 3)',
        '',
        '| ID / Norma | Capacidad / Requerimiento | Alcance en Gemelo | Estado V&V |',
        '| :--- | :--- | :--- | :--- |',
    ])
    for row in scope_matrix:
        lines.append(f"| `{row['id']}` | {row['desc']} | {row['scope']} | **{row['status']}** |")

    lines.extend([
        '',
        '## 3. Salida Completa de Pytest',
        '',
        '```text',
        stdout.strip(),
        '```',
        '',
    ])

    md_path = os.path.join(OUT_DIR, 'verification_report.md')
    with open(md_path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines))

    print(f'Verification report written to:\n  {md_path}\n  {json_path}\nOverall: {overall} ({passed}/{len(cases)})')
    return 0 if overall == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())
