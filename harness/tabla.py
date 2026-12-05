# Etapa 6 (v2): tablas de la corrida completa. Lee salidas/<malla>/r_*.json, salidas/<malla>/l_*/{cinematico,fisica}.json y
# defectos/; escribe resultados/{rigging.csv, locomocion.csv, defectos.csv, clasificacion.csv, tablas.json, TABLAS.md}.
# python3 tabla.py <dir_completa>
import csv
import json
import os
import sys

B = sys.argv[1] if len(sys.argv) > 1 else '.'
OUT = os.path.join(B, 'resultados')
os.makedirs(OUT, exist_ok=True)
MALLAS = ['pub-humano', 'pub-4brazos', 'pub-caballo', 'privada-1', 'privada-2']
PUBLICA = {m: m.startswith('pub-') for m in MALLAS}
NOMBRE_MALLA = {'pub-humano': 'humanoide (CC0)', 'pub-4brazos': 'monstruo de 4 brazos (CC0)', 'pub-caballo': 'cuadrúpedo: caballo (CC0)',
                'privada-1': 'humanoide privado (privada-1)', 'privada-2': 'monstruo de 4 brazos privado'}
R_CONC = {'gpt_r': ('Agente GPT (gpt-6.1-terra, Codex CLI) escribe bpy', True),
          'unirig': ('UniRig (checkpoint Articulation-XL2.0)', True),
          'mesh2motion': ('Mesh2Motion (plantilla, marcadores a mano)', True),
          'referencia': ('Rig del artista (referencia)', False),
          'base_heat': ('Base clásica: esqueleto del artista + pesos de calor de Blender', False)}
L_CONC = {'gpt': ('Agente GPT (gpt-6.1-terra) camina por código', True),
          'm2m': ('Mesh2Motion «walk» (retarget + adaptador estándar)', True),
          'artista': ('Clip del artista (en el sitio + adaptador estándar)', False),
          'proc': ('Referencia procedural, método Forja', False)}
RECORRIDOS = ['recto', 'giro', 'rampa', 'escalera', 'irregular']
RBAND = ['jerarquia', 'topologia', 'dentro', 'simetria', 'cobertura', 'sangrado', 'suavidad', 'deformacion']


def leer(p):
    try:
        return json.load(open(p, encoding='utf-8'))
    except (OSError, ValueError):
        return None


def f(x, d=1):
    return '—' if x is None else (f'{x:.{d}f}' if isinstance(x, (int, float)) else str(x))


# ------------------------------------------------------------------------------------------------- pista R
filas_r = []
for m in MALLAS:
    for c, (nom, compite) in R_CONC.items():
        r = leer(os.path.join(B, 'salidas', m, f'r_{c}.json'))
        if not r:
            continue
        b = r.get('banderas', {})
        nb = [k for k in RBAND if b.get(k)]
        d = r.get('deformacion', {})
        filas_r.append({
            'malla': m, 'publica': PUBLICA[m], 'concursante': c, 'nombre': nom, 'compite': compite,
            'valido': not b.get('jerarquia', True), 'huesos': r.get('huesos'),
            'topologia': '-'.join(str(r['topologia']['extremos'][k]) for k in ('piernas', 'brazos', 'cabeza')) if 'topologia' in r else None,
            'topologia_ok': r.get('topologia', {}).get('ok'),
            'dentro_peor_pct': r.get('dentro', {}).get('peor_pct'), 'simetria_max_pct': r.get('simetria', {}).get('articulaciones_max_pct_altura'),
            'cobertura_pct': r.get('cobertura', {}).get('pct_ok'), 'sangrado_pct': r.get('sangrado', {}).get('pct_masa'),
            'suavidad': r.get('suavidad', {}).get('energia_por_arista'), 'aristas_p95_mediana_pct': d.get('p95_aristas_pct_mediana'),
            'volumen_mediana_pct': d.get('volumen_pct_mediana'), 'intersecciones_mediana': d.get('intersecciones_nuevas_mediana'),
            'cd_j2j_cm': r.get('cd_j2j_cm'), 'banderas': len(nb), 'banderas_lista': ','.join(nb) or '—', 'error': r.get('error')})
# puesto por malla: menos banderas; empate, menor deformación p95
for m in MALLAS:
    comp = sorted([x for x in filas_r if x['malla'] == m and x['compite']],
                  key=lambda x: (x['banderas'], x['aristas_p95_mediana_pct'] if x['aristas_p95_mediana_pct'] is not None else 1e9))
    for i, x in enumerate(comp):
        x['puesto'] = i + 1

# ------------------------------------------------------------------------------------------------- pista L
cal = {}
for m in ['pub-humano', 'privada-1', 'pub-caballo']:
    fz = leer(os.path.join(B, 'salidas', m, 'l_artista_recto', 'fisica.json'))
    if fz and not fz.get('no_evaluada'):
        cal[m] = {'residual_max_peso': fz['residual_media_peso'], 'equilibrio_fuera_max_pct': fz['equilibrio']['zmp_jolt_fuera_pct'],
                  'fuente': f'clip del artista de {m} en plano recto'}
cal['pub-4brazos'] = dict(cal.get('pub-humano', {}), fuente='clip del artista del humanoide público (malla de origen)')
json.dump({'regla': 'Umbrales físicos v2 por criatura = el valor del clip del artista de esa criatura en plano recto (fijado antes de correr '
           'concursantes): la bandera dice «necesita más mano invisible / peor equilibrio que el clip del propio artista».', 'valores': cal},
          open(os.path.join(OUT, 'calibracion_loco.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)

filas_l = []
for m in MALLAS:
    for c, (nom, compite) in L_CONC.items():
        for rec in RECORRIDOS:
            d = os.path.join(B, 'salidas', m, f'l_{c}_{rec}')
            k = leer(os.path.join(d, 'cinematico.json'))
            if not k:
                continue
            fz = leer(os.path.join(d, 'fisica.json')) or {}
            b = dict(k['banderas'])
            ce = cal.get(m)
            fis = not fz.get('no_evaluada') and 'residual_media_peso' in fz
            if fis and ce:
                b['residual'] = fz['residual_media_peso'] > ce['residual_max_peso']
                b['equilibrio'] = fz['equilibrio']['zmp_jolt_fuera_pct'] > ce['equilibrio_fuera_max_pct']
            elif not fis:
                b['fisica_no_evaluada'] = True
            nb = [x for x, v in b.items() if v]
            filas_l.append({
                'malla': m, 'publica': PUBLICA[m], 'concursante': c, 'nombre': nom, 'compite': compite, 'recorrido': rec,
                'desliz_cm_paso': k['deslizamiento']['cm_por_paso'], 'penetracion_max_cm': k['penetracion']['max_cm'],
                'sin_apoyo_pct': k['flotacion']['pct_cuadros_sin_apoyo'], 'limites_pct': k['limites'].get('pct_cuadros_fuera'),
                'sacudida_ms3': k['sacudida']['rms_ms3'], 'meta': k['meta']['exito'], 'tiempo_s': k['meta']['tiempo_llegada_s'],
                'distancia_final_m': k['meta']['distancia_final_m'],
                'residual_peso': fz.get('residual_media_peso') if fis else None, 'par_mano': fz.get('par_mano_media') if fis else None,
                'zmp_jolt_fuera_pct': fz['equilibrio']['zmp_jolt_fuera_pct'] if fis else None,
                'cop_real_dentro_pct': fz['equilibrio']['cop_real_dentro_pct'] if fis else None,
                'seguimiento_cm': fz.get('error_seguimiento_media_cm') if fis else None, 'determinista': fz.get('determinista') if fis else None,
                'fisica': 'sí' if fis else ('no (' + fz.get('motivo', 'sin datos') + ')'),
                'banderas': len(nb), 'banderas_lista': ','.join(nb) or '—'})

# --------------------------------------------------------------------------------------------- defectos sembrados
defs = []
def dv(m, nombre):
    return leer(os.path.join(B, 'defectos', m, nombre))
for m in ['privada-1', 'pub-humano']:
    ref = leer(os.path.join(B, 'salidas', m, 'r_referencia.json'))
    for d, met, fn in (('pesos_brazos', 'sangrado', lambda r: r['sangrado']['pct_masa']),
                       ('hueso_fuera', 'dentro', lambda r: r['dentro']['peor_pct']),
                       ('hueso_nulo', 'jerarquia', lambda r: len(r['jerarquia']['huesos_nulos'])),
                       ('sin_brazo', 'topologia', lambda r: '-'.join(str(r['topologia']['extremos'][k]) for k in ('piernas', 'brazos', 'cabeza'))),
                       ('pesos_sin_normalizar', 'cobertura', lambda r: r['cobertura']['pct_ok']),
                       ('ruido_pesos', 'suavidad', lambda r: r['suavidad']['energia_por_arista']),
                       ('raiz_doble', 'jerarquia', lambda r: len(r['jerarquia']['raices']))):
        r = dv(m, f'r_{d}.json')
        if not r or not ref:
            continue
        defs.append({'malla': m, 'pista': 'R', 'defecto': d, 'metrica': met, 'limpio': fn(ref), 'con_defecto': fn(r),
                     'detecta': bool(r['banderas'].get(met)) and not ref['banderas'].get(met),
                     'otras': ','.join(k for k in RBAND if r['banderas'].get(k) and k != met) or '—'})
    base_k = leer(os.path.join(B, 'salidas', m, 'l_proc_recto', 'cinematico.json'))
    base_f = leer(os.path.join(B, 'salidas', m, 'l_proc_recto', 'fisica.json'))
    if not base_k:
        continue
    def kin(dd):
        return leer(os.path.join(B, 'defectos', m, f'l_{dd}', 'cinematico.json'))
    def fis(dd):
        return leer(os.path.join(B, 'defectos', m, f'l_{dd}', 'fisica.json'))
    chk = [('deslizar3', 'deslizamiento cm/paso', lambda k, f_: k['deslizamiento']['cm_por_paso'], 'sube ~3', lambda a, b: b - a > 2.0, 'k'),
           ('penetrar2', 'penetración máx. cm', lambda k, f_: k['penetracion']['max_cm'], 'sube ~2', lambda a, b: b - a > 1.5, 'k'),
           ('flotar5', 'sin apoyo %', lambda k, f_: k['flotacion']['pct_cuadros_sin_apoyo'], '100 %', lambda a, b: b > 90, 'k'),
           ('flotar5', 'Jolt: residual vertical ×peso', lambda k, f_: f_['residual_vertical_media_peso'], 'sube', lambda a, b: b > a + 0.05, 'f'),
           ('penetrar2', 'Jolt: residual vertical ×peso', lambda k, f_: f_['residual_vertical_media_peso'], 'baja (el suelo empuja)', lambda a, b: b < a - 0.02, 'f'),
           ('arrastre3', 'Jolt: residual ×peso', lambda k, f_: f_['residual_media_peso'], 'sube', lambda a, b: b > a, 'f'),
           ('inclinar15', 'Jolt: par de la mano', lambda k, f_: f_['par_mano_media'], 'sube', lambda a, b: b > a * 1.1, 'f'),
           ('ladear12', 'Jolt: ZMP fuera del apoyo %', lambda k, f_: f_['equilibrio']['zmp_jolt_fuera_pct'], 'sube', lambda a, b: b > a, 'f'),
           ('deslizar3', 'Jolt: residual ×peso', lambda k, f_: f_['residual_media_peso'], 'no aplica (solo se mueve el pie)', None, 'f')]
    for dd, met, fn, esp, ok, tipo in chk:
        k, f_ = kin(dd), fis(dd)
        if not k or (tipo == 'f' and (not f_ or f_.get('no_evaluada') or not base_f)):
            continue
        a, bb = fn(base_k, base_f), fn(k, f_)
        defs.append({'malla': m, 'pista': 'L', 'defecto': dd, 'metrica': met, 'limpio': round(a, 3), 'con_defecto': round(bb, 3),
                     'esperado': esp, 'detecta': None if ok is None else bool(ok(a, bb)), 'otras': '—'})


# ------------------------------------------------------------------------------------------------ clasificación
def clasif():
    out = []
    for pista, filas, conc in (('R', filas_r, R_CONC), ('L', filas_l, L_CONC)):
        for c, (nom, compite) in conc.items():
            for grupo, sel in (('publico', lambda x: x['publica']), ('privado', lambda x: not x['publica'])):
                xs = [x for x in filas if x['concursante'] == c and sel(x)]
                if not xs:
                    continue
                fila = {'pista': pista, 'conjunto': grupo, 'concursante': c, 'nombre': nom, 'compite': compite, 'pruebas': len(xs),
                        'banderas_total': sum(x['banderas'] for x in xs), 'banderas_media': round(sum(x['banderas'] for x in xs) / len(xs), 2)}
                if pista == 'R':
                    fila['rigs_validos'] = sum(x['valido'] for x in xs)
                    fila['topologia_ok'] = sum(bool(x['topologia_ok']) for x in xs)
                    ap = [x['aristas_p95_mediana_pct'] for x in xs if x['aristas_p95_mediana_pct'] is not None]
                    fila['deform_p95_media_pct'] = round(sum(ap) / len(ap), 1) if ap else None
                else:
                    fila['metas'] = sum(x['meta'] for x in xs)
                    fila['desliz_media_cm'] = round(sum(x['desliz_cm_paso'] for x in xs) / len(xs), 2)
                    fila['penetr_media_cm'] = round(sum(x['penetracion_max_cm'] for x in xs) / len(xs), 2)
                    rs = [x['residual_peso'] for x in xs if x['residual_peso'] is not None]
                    fila['residual_media'] = round(sum(rs) / len(rs), 3) if rs else None
                    fila['fisica_evaluada'] = len(rs)
                out.append(fila)
    return out


cl = clasif()


def csv_w(nombre, filas):
    if not filas:
        return
    keys = list(dict.fromkeys(k for x in filas for k in x))
    with open(os.path.join(OUT, nombre), 'w', newline='', encoding='utf-8') as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        for x in filas:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in x.items()})


csv_w('rigging.csv', filas_r)
csv_w('locomocion.csv', filas_l)
csv_w('defectos.csv', defs)
csv_w('clasificacion.csv', cl)
json.dump({'rigging': filas_r, 'locomocion': filas_l, 'defectos': defs, 'clasificacion': cl, 'calibracion_loco': cal},
          open(os.path.join(OUT, 'tablas.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=str)

# ---------------------------------------------------------------------------------------------------- Markdown
L = ['# Tablas de la corrida completa (generadas por arnes/tabla.py; umbrales v2)', '']
L += ['## Clasificación', '', 'Menos banderas es mejor. Las filas «no compite» son referencias.', '',
      '| Pista | Conjunto | Concursante | Compite | Pruebas | Banderas (total / media) | Detalle |', '|---|---|---|---|---|---|---|']
for x in sorted(cl, key=lambda x: (x['pista'], x['conjunto'], not x['compite'], x['banderas_media'])):
    det = (f"rigs válidos {x['rigs_validos']}/{x['pruebas']}, topología {x['topologia_ok']}/{x['pruebas']}, deform. p95 {f(x['deform_p95_media_pct'])} %"
           if x['pista'] == 'R' else
           f"metas {x['metas']}/{x['pruebas']}, desliz. {x['desliz_media_cm']} cm/paso, penetr. {x['penetr_media_cm']} cm, residual {f(x['residual_media'], 2)} ×peso ({x['fisica_evaluada']} con física)")
    L.append(f"| {x['pista']} | {x['conjunto']} | {x['nombre']} | {'sí' if x['compite'] else 'no'} | {x['pruebas']} | {x['banderas_total']} / {x['banderas_media']} | {det} |")
L += ['', '## Pista R · rigging por malla', '']
for m in MALLAS:
    xs = [x for x in filas_r if x['malla'] == m]
    if not xs:
        continue
    L += [f'### {NOMBRE_MALLA[m]} (`{m}`)', '', '| Puesto | Concursante | Válido | Topología (piernas-brazos-cabeza) | Dentro peor % | Simetría máx. %H | Cobertura % | Sangrado % | Suavidad | Deform. p95 % | Volumen % | Intersec. | CD-J2J cm | Banderas |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for x in sorted(xs, key=lambda x: (not x['compite'], x.get('puesto', 99))):
        L.append(f"| {x.get('puesto', '—')} | {x['nombre']} | {'sí' if x['valido'] else 'no'} | {x['topologia']} {'ok' if x['topologia_ok'] else '✗'} | {f(x['dentro_peor_pct'])} | {f(x['simetria_max_pct'], 2)} | {f(x['cobertura_pct'])} | {f(x['sangrado_pct'], 2)} | {f(x['suavidad'], 4)} | {f(x['aristas_p95_mediana_pct'])} | {f(x['volumen_mediana_pct'])} | {f(x['intersecciones_mediana'])} | {f(x['cd_j2j_cm'])} | {x['banderas']}: {x['banderas_lista']} |")
    L.append('')
L += ['## Pista L · caminar con el rig del artista, por malla y recorrido', '']
for m in MALLAS:
    xs = [x for x in filas_l if x['malla'] == m]
    if not xs:
        continue
    L += [f'### {NOMBRE_MALLA[m]} (`{m}`)', '', '| Concursante | Recorrido | Desliz. cm/paso | Penetr. máx. cm | Sin apoyo % | Meta | Residual ×peso | Par mano | ZMP Jolt fuera % | Física | Banderas |',
          '|---|---|---|---|---|---|---|---|---|---|---|']
    for x in sorted(xs, key=lambda x: (not x['compite'], x['concursante'], RECORRIDOS.index(x['recorrido']))):
        L.append(f"| {x['nombre']} | {x['recorrido']} | {f(x['desliz_cm_paso'], 2)} | {f(x['penetracion_max_cm'], 2)} | {f(x['sin_apoyo_pct'])} | {'sí' if x['meta'] else 'no'} | {f(x['residual_peso'], 2)} | {f(x['par_mano'], 3)} | {f(x['zmp_jolt_fuera_pct'])} | {x['fisica']} | {x['banderas']}: {x['banderas_lista']} |")
    L.append('')
L += ['## Validación con defectos sembrados', '', '| Malla | Pista | Defecto | Métrica | Limpio | Con defecto | Esperado | ¿Lo detecta? | Otras banderas |', '|---|---|---|---|---|---|---|---|---|']
for x in defs:
    L.append(f"| {x['malla']} | {x['pista']} | {x['defecto']} | {x['metrica']} | {x['limpio']} | {x['con_defecto']} | {x.get('esperado', 'bandera')} | {'—' if x['detecta'] is None else ('sí' if x['detecta'] else 'NO')} | {x['otras']} |")
n_ok = sum(1 for x in defs if x['detecta'])
n_tot = sum(1 for x in defs if x['detecta'] is not None)
L += ['', f'Detectados: **{n_ok} de {n_tot}** (más {sum(1 for x in defs if x["detecta"] is None)} marcados «no aplica»).', '']
open(os.path.join(OUT, 'TABLAS.md'), 'w', encoding='utf-8').write('\n'.join(L))
print('TABLA OK', len(filas_r), 'filas R,', len(filas_l), 'filas L,', f'defectos {n_ok}/{n_tot}')
