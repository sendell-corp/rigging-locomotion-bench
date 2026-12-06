# Pista A (animación): métricas en numpy puro sobre un muestreo de comun_anim.muestrear().
# Sirve dentro de Blender (medir.py, mirar.py) y fuera (validación, tablas). Espacio de Blender: Z arriba, suelo z = 0,
# la criatura mira a -Y; el arnés la traslada a la velocidad declarada: y(t) = -v·t/24.
import json
import os

import numpy as np

FPS = 24.0
G = 9.81
HERE = os.path.dirname(os.path.abspath(__file__))

# Patrones de marcha plausibles: fase del CENTRO del apoyo de cada pie (fracción de zancada). Se comparan relativos
# (offset libre) y también con izquierda/derecha intercambiadas.
HEX = ['L1', 'L2', 'L3', 'R1', 'R2', 'R3']
PATRONES = {
    'hexapod': {
        'tripod': dict(L1=0, L2=.5, L3=0, R1=.5, R2=0, R3=.5),
        'ripple': dict(L3=0, L2=1 / 3, L1=2 / 3, R3=.5, R2=5 / 6, R1=1 / 6),
        'wave': dict(L3=0, L2=1 / 6, L1=2 / 6, R3=.5, R2=4 / 6, R1=5 / 6),
        'tetrapod': dict(L3=0, L2=1 / 3, L1=2 / 3, R3=1 / 3, R2=2 / 3, R1=0),
    },
    'quadruped': {
        'lateral_sequence_walk': dict(HL=0, FL=.25, HR=.5, FR=.75),
        'diagonal_sequence_walk': dict(HL=0, FR=.25, HR=.5, FL=.75),
        'trot': dict(FL=0, HR=0, FR=.5, HL=.5),
        'pace': dict(FL=0, HL=0, FR=.5, HR=.5),
        'canter': dict(HL=0, HR=1 / 3, FL=1 / 3, FR=2 / 3),
        'transverse_gallop': dict(HL=0, HR=.1, FL=.5, FR=.6),
        'rotary_gallop': dict(HL=0, HR=.1, FR=.5, FL=.6),
        'bound': dict(HL=0, HR=0, FL=.5, FR=.5),
    },
    'biped': {'alternating': dict(L=0, R=.5)},
}
PERMITIDOS = {
    ('hexapod', 'walk'): ['tripod', 'ripple', 'wave', 'tetrapod'],
    ('hexapod', 'run'): ['tripod'],
    ('quadruped', 'walk'): ['lateral_sequence_walk', 'diagonal_sequence_walk', 'trot'],
    ('quadruped', 'run'): ['trot', 'pace', 'canter', 'transverse_gallop', 'rotary_gallop', 'bound'],
    ('biped', 'walk'): ['alternating'],
    ('biped', 'run'): ['alternating'],
}


def umbrales(path=None):
    return json.load(open(path or os.path.join(HERE, 'umbrales.anim.json'), encoding='utf-8'))


def hull_xy(p):
    p = np.unique(np.round(p, 5), axis=0)
    if len(p) < 3:
        return p
    p = p[np.lexsort((p[:, 1], p[:, 0]))]

    def cr(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in p:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in p[::-1]:
        while len(up) >= 2 and cr(up[-2], up[-1], q) <= 0:
            up.pop()
        up.append(q)
    return np.array(lo[:-1] + up[:-1])


def dentro_poligono(pt, H, margen=0.0):
    """True si pt está dentro del polígono convexo H (antihorario) con margen (m, positivo = exige estar más dentro)."""
    if len(H) < 3:
        return False
    for i in range(len(H)):
        a, b = H[i], H[(i + 1) % len(H)]
        e = b - a
        n = np.array([-e[1], e[0]]) / max(np.linalg.norm(e), 1e-9)   # normal hacia dentro (antihorario)
        if np.dot(pt - a, n) < margen:
            return False
    return True


def tramos_ciclicos(c):
    """Número de tramos True en una señal cíclica."""
    c = np.asarray(c, bool)
    if c.all():
        return 1
    if not c.any():
        return 0
    return int((c & ~np.roll(c, 1)).sum())


def limpiar_contacto(c, hueco=2, minimo=2):
    """Señal de contacto cíclica sin parpadeos: cierra huecos de <= hueco cuadros y quita apoyos de < minimo cuadros."""
    c = np.asarray(c, bool).copy()
    n = len(c)
    if c.all() or not c.any():
        return c
    for val, lim in ((False, hueco), (True, minimo - 1)):
        # recorre tramos cíclicos de valor `val` y los invierte si son cortos
        start = int(np.argmax(c != val)) if (c == val).any() else 0
        i = 0
        seq = np.roll(c, -start)
        out = seq.copy()
        while i < n:
            if seq[i] == val:
                j = i
                while j < n and seq[j] == val:
                    j += 1
                if j - i <= lim:
                    out[i:j] = not val
                i = j
            else:
                i += 1
        c = np.roll(out, start)
        if c.all() or not c.any():
            return c
    return c


def circ(d):
    return (d + 0.5) % 1.0 - 0.5


def ajustar_patron(fases, patron):
    """Error medio (fracción de ciclo) entre las fases medidas y un patrón, con desplazamiento global óptimo."""
    ks = [k for k in patron if k in fases]
    if len(ks) < 2:
        return None
    d = np.array([fases[k] - patron[k] for k in ks]) * 2 * np.pi
    off = np.angle(np.exp(1j * d).mean()) / (2 * np.pi)
    return float(np.mean(np.abs(circ(np.array([fases[k] - patron[k] for k in ks]) - off))))


def espejo(patron):
    m = {}
    for k, v in patron.items():
        k2 = k.replace('L', '#').replace('R', 'L').replace('#', 'R') if k not in ('FL', 'FR', 'HL', 'HR') else \
            {'FL': 'FR', 'FR': 'FL', 'HL': 'HR', 'HR': 'HL'}[k]
        m[k2] = v
    return m


def medir(S, ficha, accion, v, U=None, rig_check=None):
    """S: dict de muestrear() (V (T,nv,3), H/T huesos, nombres, pies). accion: walk|run|attack. v: m/s declarada."""
    U = U or umbrales()
    u = U['comun']
    Hgt = float(ficha['size_m']['height'])
    hc = u['contacto_altura_m']
    V = np.asarray(S['V'], np.float64)
    N = len(V) - 1                       # muestras 0..N, la N repite la 0 si el ciclo cierra
    r = {'accion': accion, 'cuadros_ciclo': int(N), 'duracion_ciclo_s': N / FPS, 'velocidad_declarada_ms': v,
         'banderas': [], 'avisos': []}
    if N < 6:
        r['banderas'].append('ciclo_demasiado_corto')
        return r
    vv = 0.0 if (v is None or accion == 'attack') else float(v)
    off = np.zeros((N + 1, 3)); off[:, 1] = -vv * np.arange(N + 1) / FPS
    Vw = V + off[:, None, :]
    # ---------------------------------------------------------------- pies, contacto y deslizamiento
    pies = {k: np.asarray(ix) for k, ix in S['pies'].items()}
    manos = set(ficha.get('hands', {}).keys())
    contacto, desl_pie, pasos_pie = {}, {}, {}
    zmin_all = Vw[:, :, 2].min(1)
    for k, ix in pies.items():
        X = Vw[:, ix]
        z = X[:, :, 2]
        zmin = z.min(1)
        vz = np.gradient(zmin) * FPS
        c = np.zeros(N, bool)
        tot = 0.0
        for t in range(N):
            m = (z[t] < hc) & (z[t + 1] < hc)
            if m.any() and abs(vz[t]) < u['contacto_vel_vertical_ms']:
                c[t] = True
                d = X[t + 1][m, :2] - X[t][m, :2]
                tot += float(np.linalg.norm(d, axis=1).mean())
        contacto[k] = limpiar_contacto(c)
        desl_pie[k] = tot
        pasos_pie[k] = tramos_ciclicos(contacto[k])
    pasos = sum(pasos_pie.values())
    r['deslizamiento'] = {
        'cm_por_paso': 100 * sum(desl_pie.values()) / max(pasos, 1),
        'por_pie_cm_por_paso': {k: round(100 * desl_pie[k] / max(pasos_pie[k], 1), 2) for k in pies},
        'pasos_en_ciclo': {k: pasos_pie[k] for k in pies},
        'nota': 'suma del desplazamiento horizontal de los vértices del pie que siguen en el suelo entre cuadros, por apoyo'}
    if r['deslizamiento']['cm_por_paso'] > u['desliz_max_cm_paso']:
        r['banderas'].append('deslizamiento')
    # ---------------------------------------------------------------- penetración y flotación
    pen = max(0.0, -float(zmin_all.min()))
    r['penetracion'] = {'max_cm': 100 * pen, 'cuadros_pct': 100 * float((zmin_all[:N] < -0.005).mean())}
    if 100 * pen > u['penetracion_max_cm']:
        r['banderas'].append('penetracion')
    aire = zmin_all[:N] > hc
    r['flotacion'] = {'pct_cuadros_sin_apoyo': 100 * float(aire.mean()),
                      'altura_media_punto_mas_bajo_cm': 100 * float(np.maximum(zmin_all[:N], 0).mean())}
    lim_aire = U[accion]['aire_max_pct']
    if r['flotacion']['pct_cuadros_sin_apoyo'] > lim_aire:
        r['banderas'].append('flotacion')
    # ---------------------------------------------------------------- cierre del ciclo
    e = float(np.linalg.norm(V[N] - V[0], axis=1).max())
    r['cierre'] = {'error_max_cm': 100 * e, 'error_pct_altura': 100 * e / Hgt}
    if 100 * e / Hgt > u['cierre_max_pct_altura']:
        r['banderas'].append('cierre_ciclo')
    # ---------------------------------------------------------------- suavidad (tirones)
    # Tirón = salto de UN cuadro: la aceleración cambia de signo y se anula en la suma de 3 cuadros (+d, -2d, +d).
    # puntuación g_t = |a_t| - |a_{t-1} + a_t + a_{t+1}| (p99 sobre vértices): 2d en un salto, 0 en un quiebro de
    # velocidad (arranque/parada bruscos) y negativa en curvas suaves. Bandera si g_t > tiron_frac_altura·altura.
    sub = np.arange(0, V.shape[1], 7)
    P = V[:N, sub]
    nxt = np.concatenate([P[1:], V[N:N + 1, sub]], 0)
    a = nxt - 2 * P + np.roll(P, 1, axis=0)                  # m / cuadro², cíclico
    s3 = np.roll(a, 1, axis=0) + a + np.roll(a, -1, axis=0)
    g = np.percentile(np.linalg.norm(a, axis=2) - np.linalg.norm(s3, axis=2), 99, axis=1)
    lim_t = u['tiron_frac_altura'] * Hgt
    tir = np.nonzero(g > lim_t)[0]
    am = np.percentile(np.linalg.norm(a, axis=2), 99, axis=1)
    r['suavidad'] = {'tirones': int(len(tir)), 'cuadros_tiron': [int(x) for x in tir][:12],
                     'salto_max_cm': 100 * float(max(g.max(), 0)) / 2, 'umbral_salto_cm': 100 * lim_t / 2,
                     'acel_p99_mediana_cm_cuadro2': 100 * float(np.median(am)), 'acel_p99_max_cm_cuadro2': 100 * float(am.max())}
    if len(tir) > U[accion]['tirones_max']:
        r['banderas'].append('tirones')
    # ---------------------------------------------------------------- estabilidad (CM vs polígono de apoyo)
    com = Vw[:N].mean(1)
    est, evald = 0, 0
    for t in range(N):
        pts = Vw[t][Vw[t, :, 2] < hc][:, :2]
        if len(pts) < 3:
            continue
        H = hull_xy(pts)
        evald += 1
        if dentro_poligono(com[t, :2], H, 0.0):
            est += 1
    # ---------------------------------------------------------------- modo de marcha y coordinación
    fam = ficha.get('gait_family', 'biped').split(':')[0].strip()
    if fam.startswith('gorilla'):
        mano_pct = max((contacto[h].mean() for h in manos), default=0)
        fam = 'quadruped' if mano_pct >= 0.2 else 'biped'
        r['modo_gorila'] = {'mano_en_suelo_pct': 100 * float(mano_pct), 'modo': fam}
    mapa = {}
    if fam == 'quadruped' and manos:      # gorila sobre nudillos: manos = patas delanteras
        lg = ficha['legs']
        for k, l in lg.items():
            mapa['HL' if l['side'] == 'left' else 'HR'] = k
        for k, h in ficha['hands'].items():
            mapa['FL' if h['side'] == 'left' else 'FR'] = k
    elif fam == 'biped':
        for k, l in ficha['legs'].items():
            mapa['L' if l['side'] == 'left' else 'R'] = k
    else:
        mapa = {k: k for k in ficha['legs']}
    r['estabilidad'] = {'cm_dentro_pct': (100 * est / evald) if evald else None, 'cuadros_evaluados': evald, 'familia': fam,
                        'nota': 'CM = centroide de los vértices deformados; apoyo = casco convexo de los vértices a < 2 cm del suelo'}
    lim_est = U[accion].get('estabilidad_min_pct', {}).get(fam)
    if lim_est is not None and evald and r['estabilidad']['cm_dentro_pct'] < lim_est:
        r['banderas'].append('estabilidad')
    if accion in ('walk', 'run'):
        sen = {g: contacto[k] for g, k in mapa.items()}
        tr = {g: tramos_ciclicos(c) for g, c in sen.items()}
        duty = {g: float(c.mean()) for g, c in sen.items()}
        r['marcha'] = {'familia': fam, 'pies': mapa, 'factor_apoyo': {g: round(d, 3) for g, d in duty.items()},
                       'apoyos_por_ciclo': tr}
        sin_paso = [g for g in sen if tr[g] == 0 or sen[g].all()]
        mz = [tr[g] for g in sen if g not in sin_paso]
        if sin_paso:
            r['marcha']['pies_sin_paso'] = sin_paso
            r['banderas'].append('pies_sin_paso')
        if mz and len(set(mz)) == 1:
            mh = mz[0]
            fases = {}
            for g, c in sen.items():
                if g in sin_paso:
                    continue
                z = (c.astype(float) * np.exp(-2j * np.pi * mh * np.arange(N) / N)).sum()
                fases[g] = float((-np.angle(z) / (2 * np.pi)) % 1.0)
            r['marcha']['fases_centro_apoyo'] = {g: round(f, 3) for g, f in fases.items()}
            mejor = (None, 9.0)
            for nm in PERMITIDOS[(fam, accion)]:
                p = PATRONES[fam][nm]
                for q in (p, espejo(p)):
                    err = ajustar_patron(fases, q)
                    if err is not None and err < mejor[1]:
                        mejor = (nm, err)
            todos = {}
            for nm, p in PATRONES[fam].items():
                errs = [x for x in (ajustar_patron(fases, p), ajustar_patron(fases, espejo(p))) if x is not None]
                if errs:
                    todos[nm] = round(min(errs), 3)
            r['marcha']['patron'] = mejor[0]
            r['marcha']['error_patron'] = round(mejor[1], 3) if mejor[0] else None
            r['marcha']['errores_todos'] = todos
            if mejor[0] is None or mejor[1] > U['comun']['marcha_error_max'] or len(fases) < len(sen):
                r['banderas'].append('coordinacion_marcha')
        elif mz:
            r['marcha']['incoherente'] = 'los pies dan distinto número de pasos por ciclo'
            r['banderas'].append('coordinacion_marcha')
        dm = float(np.mean(list(duty.values()))) if duty else 0
        r['marcha']['factor_apoyo_medio'] = round(dm, 3)
        if accion == 'walk' and dm < U['walk']['factor_apoyo_min']:
            r['banderas'].append('no_es_caminar')
        if accion == 'run' and dm > U['run']['factor_apoyo_max']:
            r['banderas'].append('no_es_correr')
        hh = float(ficha.get('hip_height_m', Hgt / 2))
        r['froude'] = vv * vv / (G * hh)
        if vv <= 0:
            r['banderas'].append('sin_velocidad')
        # balanceo de brazos (informativo)
        if ficha.get('arms'):
            nm = S['nombres']
            amp = {}
            for k, a_ in ficha['arms'].items():
                b = a_['chain'][-1]
                if b in nm:
                    p = np.asarray(S['T'])[:N, nm.index(b)]
                    amp[k] = round(100 * float(np.ptp(p[:, 1])), 1)
            r['brazos_amplitud_y_cm'] = amp
    # ---------------------------------------------------------------- ataque
    if accion == 'attack':
        nm = S['nombres']
        Tt = np.asarray(S['T'], np.float64)
        cand = [b for b in ficha.get('strikers', []) if b in nm]
        ua = U['attack']
        best = None
        for b in cand:
            p = Tt[:, nm.index(b)]
            sp = np.linalg.norm(np.diff(p, axis=0), axis=1) * FPS          # velocidad entre cuadros t -> t+1
            tpk = int(np.argmax(sp))
            u_ = p[min(tpk + 1, N)] - p[tpk]
            u_ = u_ / max(np.linalg.norm(u_), 1e-9)
            proj = (p - p[0]) @ u_
            ta = int(np.argmin(proj[:tpk + 1]))
            th = tpk + int(np.argmax(proj[tpk:min(N, tpk + 12) + 1]))
            travel = float(proj[th] - proj[ta])
            if best is None or travel > best['travel']:
                best = dict(b=b, p=p, sp=sp, tpk=tpk, ta=ta, th=th, travel=travel, antic=float(max(0.0, -proj[ta])))
        if best is None:
            r['banderas'].append('sin_efector')
        else:
            b, sp, tpk, ta, th, travel, antic = (best[k] for k in ('b', 'sp', 'tpk', 'ta', 'th', 'travel', 'antic'))
            # golpes: picos de velocidad > 60 % del máximo separados al menos 6 cuadros
            picos = [t for t in range(len(sp)) if sp[t] >= sp[t - 1] and sp[t] >= sp[(t + 1) % len(sp)] and sp[t] > 0.6 * sp[tpk]]
            sep = []
            for t in picos:
                if not sep or t - sep[-1] >= 6:
                    sep.append(t)
            r['ataque'] = {'efector': b, 'recorrido_golpe_m': travel, 'recorrido_pct_altura': 100 * travel / Hgt,
                           'cuadro_vel_pico': tpk, 'cuadro_golpe': th, 'cuadro_anticipacion': ta,
                           'anticipacion_m': antic, 'anticipacion_pct_recorrido': 100 * antic / max(travel, 1e-9),
                           'cuadros_anticipacion_a_pico': tpk - ta, 'vel_pico_ms': float(sp[tpk]),
                           'picos_velocidad': len(sep), 'cuadros_recuperacion': N - th,
                           'vuelve_inicio_cm': 100 * float(np.linalg.norm(V[N] - V[0], axis=1).max()),
                           'nota': 'golpe = tramo de máxima velocidad del efector; anticipación = retroceso contra la dirección del golpe antes del pico'}
            if 100 * travel / Hgt < ua['alcance_min_pct_altura']:
                r['banderas'].append('golpe_debil')
            if 100 * antic / max(travel, 1e-9) < ua['anticipacion_min_pct_alcance'] or tpk - ta < ua['anticipacion_min_cuadros']:
                r['banderas'].append('sin_anticipacion')
            if len(sep) > ua['golpes_max']:
                r['banderas'].append('varios_golpes')
            if N - th < ua['recuperacion_min_cuadros']:
                r['banderas'].append('sin_recuperacion')
    # ---------------------------------------------------------------- rig intacto
    if rig_check:
        r['rig'] = rig_check
        if rig_check.get('max_desplazamiento_m', 0) > u['rig_reposo_tol_m'] or rig_check.get('huesos_borrados'):
            r['banderas'].append('rig_modificado')
    # duración plausible
    if not (U[accion]['ciclo_min_s'] <= N / FPS <= U[accion]['ciclo_max_s']):
        r['banderas'].append('duracion_fuera_de_rango')
    r['n_banderas'] = len(r['banderas'])
    return r


EN = {'deslizamiento': 'foot_sliding', 'penetracion': 'ground_penetration', 'flotacion': 'floating', 'cierre_ciclo': 'loop_not_closed',
      'tirones': 'pops', 'estabilidad': 'unstable_support', 'pies_sin_paso': 'feet_not_stepping',
      'coordinacion_marcha': 'implausible_gait_coordination', 'no_es_caminar': 'not_a_walk', 'no_es_correr': 'not_a_run',
      'sin_velocidad': 'no_speed', 'golpe_debil': 'weak_strike', 'sin_anticipacion': 'no_anticipation',
      'varios_golpes': 'several_strikes', 'sin_recuperacion': 'no_recovery', 'sin_efector': 'no_effector',
      'rig_modificado': 'rig_modified', 'duracion_fuera_de_rango': 'duration_out_of_range', 'sin_accion_valida': 'no_valid_action',
      'ciclo_demasiado_corto': 'cycle_too_short'}


def resumen_texto(r):
    """Resumen corto para el concursante (lo que devuelve medir.sh/mirar.sh)."""
    L = [f"action {r['accion']}: cycle {r['cuadros_ciclo']} frames ({r.get('duracion_ciclo_s', 0):.2f} s), declared speed {r.get('velocidad_declarada_ms')} m/s"]
    if 'deslizamiento' in r:
        L.append(f"foot sliding: {r['deslizamiento']['cm_por_paso']:.2f} cm per step; per foot {r['deslizamiento']['por_pie_cm_por_paso']}; steps/foot {r['deslizamiento']['pasos_en_ciclo']}")
        L.append(f"ground penetration: max {r['penetracion']['max_cm']:.2f} cm; frames with nothing touching the ground: {r['flotacion']['pct_cuadros_sin_apoyo']:.1f} %")
        L.append(f"loop closure error: {r['cierre']['error_max_cm']:.2f} cm; one-frame pops: {r['suavidad']['tirones']} at frames {r['suavidad']['cuadros_tiron']} (largest jump {r['suavidad']['salto_max_cm']:.1f} cm)")
        e_ = r['estabilidad']['cm_dentro_pct']
        L.append(f"center of mass over support polygon: {'n/a' if e_ is None else f'{e_:.0f} %'} of frames with ground contact ({r['estabilidad']['familia']})")
    if 'marcha' in r:
        g = r['marcha']
        L.append(f"gait: closest plausible pattern {g.get('patron')} (error {g.get('error_patron')} of a cycle); duty factor {g.get('factor_apoyo')}; stance-centre phases {g.get('fases_centro_apoyo')}")
    if 'ataque' in r:
        a = r['ataque']
        L.append(f"attack: effector {a['efector']}, strike travel {a['recorrido_golpe_m']:.2f} m, wind-up extreme at frame {a['cuadro_anticipacion']}, peak speed {a['vel_pico_ms']:.1f} m/s at frame {a['cuadro_vel_pico']}, hit at frame {a['cuadro_golpe']}, anticipation {a['anticipacion_m']:.2f} m ({a['anticipacion_pct_recorrido']:.0f} % of travel), speed peaks {a['picos_velocidad']}, recovery {a['cuadros_recuperacion']} frames")
    for x in r.get('avisos', []):
        L.append('note: ' + x)
    L.append('FLAGS: ' + (', '.join(EN.get(b, b) for b in r['banderas']) if r['banderas'] else 'none'))
    return '\n'.join(L)
