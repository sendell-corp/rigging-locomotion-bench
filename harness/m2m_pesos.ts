// Concursante R2, Mesh2Motion (paso 2 de 3): los pesos con el algoritmo de la propia app (SkinningAlgorithm, commit
// 342da149 de mesh2motion-app), sin tocarlo. Corrección de cabeza desactivada (es un interruptor del usuario).
// npx tsx m2m_pesos.ts <ajuste.json> <pesos.json> [all-fingers|thumb-and-index|simplified-hand|single-bone]
// La variante de mano es el desplegable de la app (HandHelper.modify_hand_skeleton), aplicado antes de la piel como en la app.
import { readFileSync, writeFileSync } from 'node:fs'
import { Bone, BufferGeometry, Float32BufferAttribute, Uint32BufferAttribute, Vector3 } from 'three'
import SkinningAlgorithm from '../m2m-app/src/lib/solvers/SkinningAlgorithm.ts'
import { SkeletonType, HandSkeletonType } from '../m2m-app/src/lib/enums/SkeletonType.ts'
import { HandHelper } from '../m2m-app/src/lib/processes/load-skeleton/HandHelper.ts'
import { Utility } from '../m2m-app/src/lib/Utilities.ts'

const [entrada, salida, mano = 'all-fingers'] = process.argv.slice(2)
const a = JSON.parse(readFileSync(entrada, 'utf8'))
const geo = new BufferGeometry()
geo.setAttribute('position', new Float32BufferAttribute(a.posiciones, 3))
geo.setIndex(new Uint32BufferAttribute(a.indices, 1))
geo.computeVertexNormals()

const huesos = new Map<string, Bone>()
const mundo = new Map<string, Vector3>()
for (const h of a.huesos) {
  const b = new Bone(); b.name = h.nombre; huesos.set(h.nombre, b); mundo.set(h.nombre, new Vector3(...h.pos))
}
let raiz: Bone | null = null
for (const h of a.huesos) {
  const b = huesos.get(h.nombre)!
  if (h.padre) {
    huesos.get(h.padre)!.add(b)
    b.position.copy(mundo.get(h.nombre)!).sub(mundo.get(h.padre)!)
  } else { raiz = b; b.position.copy(mundo.get(h.nombre)!) }
}
const caballo = a.plantilla === 'horse'
if (!caballo && mano !== 'all-fingers') new HandHelper().modify_hand_skeleton(raiz!, mano as HandSkeletonType)
raiz!.updateMatrixWorld(true)
const t0 = Date.now()
const alg = new SkinningAlgorithm(raiz!, caballo ? SkeletonType.Horse : SkeletonType.Human)
alg.set_geometry(geo)
const [idx, w] = alg.calculate_indexes_and_weights()
const lista = Utility.bone_list_from_hierarchy(raiz!).map(b => b.name)
writeFileSync(salida, JSON.stringify({ mano: caballo ? 'n/a' : mano, plantilla: a.plantilla ?? 'human', huesos: lista, indices: idx, pesos: w, ms: Date.now() - t0 }))
console.log('M2M PESOS OK', lista.length, 'huesos', idx.length / 4, 'vertices', Date.now() - t0, 'ms')
