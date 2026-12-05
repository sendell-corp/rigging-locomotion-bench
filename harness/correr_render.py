# Renders idénticos de la pista L (para el video, los pares a ciegas y el repositorio). Python de Blender; llama a Blender.
# python correr_render.py <lista.json>   cada elemento: {malla, carpeta (salidas/<m>/l_<c>_<r>), recorrido, salida}
import json, os, subprocess, sys
AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
BL = os.environ.get('BLENDER', r'C:\Program Files\Blender Foundation\Blender 4.2\blender.exe')
for t in json.load(open(sys.argv[1], encoding='utf-8')):
    ficha = json.load(open(os.path.join(RAIZ, 'entradas', t['malla'], 'ficha.json'), encoding='utf-8'))
    out = os.path.join(RAIZ, t['salida'])
    os.makedirs(os.path.dirname(out), exist_ok=True)
    if os.path.exists(out):
        print('YA', t['salida'], flush=True)
        continue
    r = subprocess.run([BL, '-b', '--factory-startup', '-noaudio', '-P', os.path.join(AQUI, 'render_clip.py'), '--',
                        os.path.join(RAIZ, 'entradas', t['malla'], 'rig_ref.glb'), os.path.join(RAIZ, t['carpeta'], 'colocado.npz'),
                        out, t['recorrido'], ficha['raiz'], str(t.get('segundos', 12))], capture_output=True, text=True, errors='replace')
    print(([l for l in r.stdout.splitlines() if 'RENDER OK' in l] or ['ERROR ' + t['salida'] + ' ' + r.stdout[-300:] + r.stderr[-300:]])[0], flush=True)
print('RENDER FIN')
