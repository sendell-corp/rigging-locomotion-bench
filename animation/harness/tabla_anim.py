# Pista A: tablas. python3 tabla_anim.py  ->  v2/resultados/TABLAS-ANIM.md + tablas-anim.json
import glob, json, os, re, sys
A = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V2 = os.path.dirname(A)
C = [('gpt', 'GPT gpt-6.1-terra (Codex, ultra)'), ('sonnet', 'Claude Sonnet 5.5 (claude-sonnet-5-5)'),
     ('opus', 'Claude Opus 5.5 (claude-opus-5-5)'), ('fable', 'Claude Fable 5.2 (claude-fable-5-2)')]
CR = [('1', 'bicho 6 patas'), ('3', 'centauro'), ('5', 'gorila')]
AC = ['walk', 'run', 'attack']
ACN = {'walk': 'caminar', 'run': 'correr', 'attack': 'atacar'}
VIS = {}
pv = os.path.join(A, 'juicio_visual.json')
if os.path.exists(pv):
    VIS = json.load(open(pv, encoding='utf-8'))


def cargar(c, t):
    p = os.path.join(A, 'resultados', c, t + '.json')
    if not os.path.exists(p):
        return None
    return json.load(open(p, encoding='utf-8'))


def nb(r):
    if r is None:
        return None
    if 'sin_accion_valida' in r.get('banderas', []):
        return 8
    return len(r.get('banderas', []))


def uso(c, t):
    L = os.path.join(A, 'logs', f'{c}_{t}.jsonl')
    u = {'segundos': None, 'turnos': None, 'herramientas': 0, 'look': 0, 'measure': 0, 'bpy': 0, 'imagenes_vistas': 0,
         'coste_usd': None, 'tokens_ent': None, 'tokens_sal': None}
    hl = os.path.join(os.environ.get('ANIM_COUNTERS', 'counters'), f'{c}_{t}.log')
    if not os.path.exists(hl):
        hl = os.path.join(A, 'tareas', c, t, 'herramientas.log')
    if os.path.exists(hl):
        for ln in open(hl):
            k = ln.split()[2] if len(ln.split()) > 2 else ''
            if k in ('look', 'measure', 'bpy'):
                u[k] += 1
    ag = os.path.join(A, 'logs', 'agentes.txt')
    if os.path.exists(ag):
        for ln in open(ag):
            m = re.search(rf'fin {c} {t} codigo (\S+) segundos (\d+)', ln)
            if m:
                u['segundos'] = int(m.group(2)); u['codigo'] = int(m.group(1))
    if not os.path.exists(L):
        return u
    if c == 'gpt':
        ti = to = 0
        for ln in open(L, errors='ignore'):
            try:
                e = json.loads(ln)
            except Exception:
                continue
            it = e.get('item', {}) if isinstance(e.get('item'), dict) else {}
            if e.get('type') == 'item.completed' and it.get('type') in ('command_execution', 'mcp_tool_call', 'web_search', 'file_change'):
                u['herramientas'] += 1
            s = json.dumps(it)
            if 'view_image' in s and e.get('type') == 'item.completed':
                u['imagenes_vistas'] += 1
            if e.get('type') == 'turn.completed':
                us = e.get('usage', {})
                ti += us.get('input_tokens', 0); to += us.get('output_tokens', 0)
        u['tokens_ent'], u['tokens_sal'] = ti, to
    else:
        for ln in open(L, errors='ignore'):
            try:
                e = json.loads(ln)
            except Exception:
                continue
            if e.get('type') == 'assistant':
                for b in e.get('message', {}).get('content', []):
                    if b.get('type') == 'tool_use':
                        u['herramientas'] += 1
                        if b.get('name') == 'Read' and str(b.get('input', {}).get('file_path', '')).lower().endswith('.png'):
                            u['imagenes_vistas'] += 1
            if e.get('type') == 'result':
                u['turnos'] = e.get('num_turns'); u['coste_usd'] = e.get('total_cost_usd')
                us = e.get('usage', {})
                u['tokens_ent'] = us.get('input_tokens', 0) + us.get('cache_read_input_tokens', 0) + us.get('cache_creation_input_tokens', 0)
                u['tokens_sal'] = us.get('output_tokens', 0)
                u['modelos'] = list((e.get('modelUsage') or {}).keys())
    return u


R, U = {}, {}
for c, _ in C:
    for n, _ in CR:
        for a in AC:
            t = f'c{n}_{a}'
            R[(c, t)] = cargar(c, t); U[(c, t)] = uso(c, t)


def celda(r):
    if r is None:
        return '—'
    if 'error' in r:
        return f"8 (sin acción válida: {r['error'][:60]})"
    b = r['banderas']
    det = []
    if 'deslizamiento' in r:
        det.append(f"desl {r['deslizamiento']['cm_por_paso']:.1f}")
        det.append(f"pen {r['penetracion']['max_cm']:.1f}")
    if 'marcha' in r and r['marcha'].get('patron'):
        det.append(f"{r['marcha']['patron']} {r['marcha'].get('error_patron')}")
    if 'ataque' in r:
        det.append(f"golpe {r['ataque']['recorrido_golpe_m']:.2f} m antic {r['ataque']['anticipacion_pct_recorrido']:.0f} %")
    v = r.get('velocidad_declarada_ms')
    if v and r['accion'] != 'attack':
        det.append(f"v {v:.2f}")
    return f"**{len(b)}** ({', '.join(b) if b else 'ninguna'}; {' · '.join(det)})"


out = ['# Benchmark v2 · pista A (animación): tablas', '',
       'Generado por `anim/arnes/tabla_anim.py`. Banderas «malo si…» (menos es mejor); sin acción válida = 8.',
       'Umbrales en `anim/arnes/umbrales.anim.json` y diseño en `anim/DISENO-ANIM.md` (declarados antes de correr).',
       'Rig fijo: bicho = rig de Opus (r_c1), centauro = rig de Sonnet (r_c3), gorila = rig de Sonnet (r_c5). 1 intento por tarea.', '']
tot = {}
for c, nm in C:
    vals = [nb(R[(c, f'c{n}_{a}')]) for n, _ in CR for a in AC]
    hechos = [x for x in vals if x is not None]
    tot[c] = {'banderas': sum(hechos), 'limpias': sum(1 for x in hechos if x == 0), 'tareas': len(hechos),
              'look': sum(U[(c, f'c{n}_{a}')]['look'] for n, _ in CR for a in AC),
              'imagenes': sum(U[(c, f'c{n}_{a}')]['imagenes_vistas'] for n, _ in CR for a in AC),
              'segundos': sum((U[(c, f'c{n}_{a}')]['segundos'] or 0) for n, _ in CR for a in AC),
              'coste_usd': round(sum((U[(c, f'c{n}_{a}')]['coste_usd'] or 0) for n, _ in CR for a in AC), 2),
              'tokens_ent': sum((U[(c, f'c{n}_{a}')]['tokens_ent'] or 0) for n, _ in CR for a in AC),
              'tokens_sal': sum((U[(c, f'c{n}_{a}')]['tokens_sal'] or 0) for n, _ in CR for a in AC)}
    if VIS:
        vv = [VIS.get(f'{c}/c{n}_{a}', {}).get('juicio') for n, _ in CR for a in AC]
        tot[c]['visual'] = {k: vv.count(k) for k in ('bueno', 'mediocre', 'roto')}
out += ['## Clasificación (suma de banderas en las 9 tareas)', '',
        '| Concursante | Banderas | Tareas limpias | Tareas puntuadas | Llamadas a LOOK | PNG abiertos | Juicio visual (bueno/mediocre/roto) | Tiempo total | Uso |',
        '|---|---|---|---|---|---|---|---|---|']
for c, nm in sorted(C, key=lambda x: (tot[x[0]]['banderas'] + 8 * (9 - tot[x[0]]['tareas']), -tot[x[0]]['limpias'])):
    t_ = tot[c]
    vis = '/'.join(str(t_.get('visual', {}).get(k, '—')) for k in ('bueno', 'mediocre', 'roto')) if VIS else '—'
    usod = f"{t_['tokens_ent'] + t_['tokens_sal']:,} tokens (Codex)".replace(',', ' ') if c == 'gpt' else f"{t_['coste_usd']} USD de lista"
    out.append(f"| {nm} | **{t_['banderas']}** | {t_['limpias']} | {t_['tareas']}/9 | {t_['look']} | {t_['imagenes']} | {vis} | {t_['segundos'] // 60} min | {usod} |")
for n, cn in CR:
    out += ['', f'## Criatura {n} · {cn}', '', '| Acción | ' + ' | '.join(nm for _, nm in C) + ' |', '|---' * (len(C) + 1) + '|']
    for a in AC:
        fila = [celda(R[(c, f'c{n}_{a}')]) for c, _ in C]
        if VIS:
            fila = [f + (f" · visual: **{VIS.get(f'{c}/c{n}_{a}', {}).get('juicio', '—')}**" if R[(c, f'c{n}_{a}')] else '') for f, (c, _) in zip(fila, C)]
        out.append(f'| {ACN[a]} | ' + ' | '.join(fila) + ' |')
out += ['', '## Uso por tarea', '', '| Concursante | Tarea | Tiempo (s) | Herramientas (todas) | look / measure / bpy | PNG abiertos | Turnos | Tokens | Coste lista (USD) | Modelo servido |',
        '|---|---|---|---|---|---|---|---|---|---|']
for c, _ in C:
    for n, _ in CR:
        for a in AC:
            u = U[(c, f'c{n}_{a}')]
            tk = f"{u['tokens_ent']} ent / {u['tokens_sal']} sal" if u['tokens_ent'] is not None else '—'
            out.append(f"| {c} | c{n}_{a} | {u['segundos'] if u['segundos'] is not None else '—'} | {u['herramientas']} | {u['look']} / {u['measure']} / {u['bpy']} | {u['imagenes_vistas']} | {u['turnos'] or '—'} | {tk} | {round(u['coste_usd'], 2) if u['coste_usd'] else '—'} | {', '.join(u.get('modelos', [])) or ('gpt-6.1-terra' if c == 'gpt' else '—')} |")
if VIS:
    out += ['', '## Juicio visual (Claude, mirando clips y hojas)', '']
    for k, v in sorted(VIS.items()):
        out.append(f"- `{k}`: **{v.get('juicio')}** — {v.get('nota', '')}")
open(os.path.join(V2, 'resultados', 'TABLAS-ANIM.md'), 'w').write('\n'.join(out) + '\n')
json.dump({'totales': tot, 'tareas': {f'{c}/{t}': {'metricas': R[(c, t)], 'uso': U[(c, t)]} for (c, t) in R}},
          open(os.path.join(V2, 'resultados', 'tablas-anim.json'), 'w'), indent=1, default=str, ensure_ascii=False)
print('\n'.join(out[:16]))
