# Retarget estándar (el mismo para todos los clips de biblioteca): rotaciones de mundo relativas al reposo, por nombre.
#   R_mundo(destino) = [R_mundo(fuente) · R_reposo(fuente)⁻¹] · R_reposo(destino)
# Los huesos del destino sin pareja siguen a su padre (FK rígida desde el reposo). La traslación de la raíz se escala con la
# altura de la cadera. Sin clavado de pies ni IK: el resultado es el clip tal cual lo daría una biblioteca sin limpieza.
# python retarget.py <clip_fuente.npz> <ref_destino.npz> <mapa.json> <clave_mapa> <salida.npz>
import json
import sys

import numpy as np

src_p, ref_p, mapa_p, clave, out = sys.argv[1:6]
S = dict(np.load(src_p))
R = dict(np.load(ref_p))
mapa = json.load(open(mapa_p, encoding='utf-8'))[clave]       # {hueso_fuente: hueso_destino o [destinos]}
ns = [str(x) for x in S['nombres']]
nt = [str(x) for x in R['nombres']]
padres = list(R['padres'])
pareja = {}
for a, b in mapa['huesos'].items():
    for d in ([b] if isinstance(b, str) else b):
        pareja[nt.index(d)] = ns.index(a)
rs, rt = mapa['raiz_fuente'], mapa['raiz_destino']
i_rs, i_rt = ns.index(rs), nt.index(rt)
esc = R['reposo'][i_rt][2, 3] / S['reposo'][i_rs][2, 3]          # altura de la raíz (cadera) destino / fuente
T = len(S['poses'])
P = np.zeros((T, len(nt), 4, 4))
Rrest_t = R['reposo'][:, :3, :3]
Prest_t = R['reposo'][:, :3, 3]
for t in range(T):
    for b in range(len(nt)):                                  # orden jerárquico (los padres van antes)
        p = padres[b]
        if b in pareja:
            k = pareja[b]
            d = S['poses'][t, k, :3, :3] @ np.linalg.inv(S['reposo'][k][:3, :3])
            d = d / np.cbrt(np.linalg.det(d))                  # quita la escala del objeto si la hubiera
            Rw = d @ Rrest_t[b]
        elif p >= 0:
            Rw = P[t, p, :3, :3] @ np.linalg.inv(Rrest_t[p]) @ Rrest_t[b]
        else:
            Rw = Rrest_t[b]
        if b == i_rt:
            pos = Prest_t[b] + esc * (S['poses'][t, i_rs, :3, 3] - S['reposo'][i_rs][:3, 3])
        elif p >= 0:
            pos = P[t, p, :3, 3] + (P[t, p, :3, :3] @ np.linalg.inv(Rrest_t[p])) @ (Prest_t[b] - Prest_t[p])
        else:
            pos = Prest_t[b]
        P[t, b, :3, :3] = Rw
        P[t, b, :3, 3] = pos
        P[t, b, 3, 3] = 1
np.savez(out, nombres=np.array(nt), reposo=R['reposo'], poses=P, fps=30.0, accion='retarget:' + str(S.get('accion', '')),
         duracion=T / 30.0)
print('RETARGET OK', out, 'cuadros', T, 'parejas', len(pareja), 'escala raiz', round(float(esc), 3))
