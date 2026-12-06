# Pista A: mide una acción después del guion del concursante (misma sesión de Blender).
# blender -b rig.blend -P anim_script.py -P medir.py -- <accion> <ficha.json> <salida_dir> [info_rig.json] [--guardar]
import json, os, sys, traceback
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import comun_anim as ca
import metricas_anim as ma


def medir_accion(accion, ficha_p, out, info_p=None, guardar=False):
    os.makedirs(out, exist_ok=True)
    ficha = json.load(open(ficha_p, encoding='utf-8'))
    try:
        arm, body, act, info = ca.preparar(accion)
        rc = ca.reposo_cambiado(arm, info_p)
        S = ca.muestrear(arm, body, info['f0'], info['f1'], ficha)
        r = ma.medir(S, ficha, accion, info['velocidad_declarada'], rig_check=rc)
        r['avisos'] = info['avisos'] + r.get('avisos', [])
        r['f0'], r['f1'] = info['f0'], info['f1']
        if info['velocidad_declarada'] is None and accion != 'attack':
            r['avisos'].append('the action has no speed_mps custom property: speed taken as 0')
        if guardar:
            np.savez_compressed(os.path.join(out, f'muestreo_{accion}.npz'), V=S['V'].astype(np.float32), V0=S['V0'],
                                H=S['H'], T=S['T'], nombres=np.array(S['nombres']), frames=S['frames'], tris=S['tris'],
                                velocidad=np.float64(info['velocidad_declarada'] or 0.0),
                                **{f'pie_{k}': v for k, v in S['pies'].items()})
    except Exception as e:
        traceback.print_exc()
        r = {'accion': accion, 'error': str(e)[:500], 'banderas': ['sin_accion_valida'], 'n_banderas': 1}
    json.dump(r, open(os.path.join(out, f'metricas_{accion}.json'), 'w'), indent=1, default=float)
    txt = ma.resumen_texto(r) if 'error' not in r else f"ERROR measuring action {accion}: {r['error']}"
    open(os.path.join(out, f'metricas_{accion}.txt'), 'w').write(txt + '\n')
    print('=== METRICS ===\n' + txt)
    return r


if __name__ == '__main__':
    a = ca.args()
    pos = [x for x in a if not x.startswith('--')]
    medir_accion(pos[0], pos[1], pos[2], pos[3] if len(pos) > 3 else None, '--guardar' in a)
