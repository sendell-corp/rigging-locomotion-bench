# Corre una lista de trabajos de la pista L en el PC viejo: loco.py (Python de Blender) y luego fisica.ts (Node), en serie.
# python correr_l.py <trabajos.json>     cada trabajo: {malla, clip, recorrido, salida, en_sitio, sembrar, etiqueta, sin_fisica}
import json, os, subprocess, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
PY = sys.executable
for t in json.load(open(sys.argv[1], encoding='utf-8')):
    m = t['malla']
    e = os.path.join(RAIZ, 'entradas', m)
    sal = os.path.join(RAIZ, t['salida'])
    cmd = [PY, os.path.join(AQUI, 'loco.py'), os.path.join(e, 'ref.npz'), os.path.join(e, 'ficha.json'), os.path.join(RAIZ, t['clip']),
           t['recorrido'], sal, '--etiqueta', t.get('etiqueta', '')]
    if t.get('en_sitio'):
        cmd.append('--en-sitio')
    if t.get('sembrar'):
        cmd += ['--sembrar', t['sembrar']]
    r = subprocess.run(cmd, capture_output=True, text=True, encoding='utf-8', errors='replace')
    print((r.stdout.strip().splitlines() or ['?'])[-1][:220] if r.returncode == 0 else 'LOCO ERROR ' + t['salida'] + ' ' + r.stderr[-600:], flush=True)
    if r.returncode != 0 or t.get('sin_fisica'):
        continue
    # regla v2: si el clip mete la malla más de N cm bajo el suelo, la física no se evalúa (el ragdoll nacería dentro del
    # terreno y Jolt lo expulsaría: la cifra sería del arranque, no del movimiento)
    U = json.load(open(os.path.join(AQUI, 'umbrales.v2.json'), encoding='utf-8'))['loco']
    cin = json.load(open(os.path.join(sal, 'cinematico.json'), encoding='utf-8'))
    if cin['penetracion']['max_cm'] > U['fisica_penetracion_max_cm']:
        json.dump({'no_evaluada': True, 'motivo': 'penetración %.1f cm > %s cm' % (cin['penetracion']['max_cm'], U['fisica_penetracion_max_cm'])},
                  open(os.path.join(sal, 'fisica.json'), 'w', encoding='utf-8'), ensure_ascii=False)
        print('FISICA NO EVALUADA', t['salida'], 'penetración', round(cin['penetracion']['max_cm'], 1), flush=True)
        continue
    r = subprocess.run(['node', 'fisica.ts', os.path.join(sal, 'fisica_entrada.json'), os.path.join(sal, 'fisica.json')], cwd=AQUI,
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
    print((r.stdout.strip().splitlines() or ['?'])[-1][:220] if r.returncode == 0 else 'FISICA ERROR ' + t['salida'] + ' ' + r.stderr[-600:], flush=True)
print('CORRER_L FIN')
