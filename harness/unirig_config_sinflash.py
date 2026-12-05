# Copia las configuraciones de piel de UniRig con la atención flash de PTv3 desactivada (en Windows la rueda de
# flash_attn 2.7.4 devuelve NaN en flash_attn_varlen_qkvpacked_func; ver logs/unirig*.log).
import os
os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'UniRig'))
m = open('configs/model/unirig_skin.yaml').read().replace('  enable_qknorm: True', '  enable_qknorm: True\n  enable_flash: False')
open('configs/model/piloto_skin_noflash.yaml', 'w').write(m)
t = open('configs/task/quick_inference_unirig_skin.yaml').read().replace('model: unirig_skin', 'model: piloto_skin_noflash')
open('configs/task/piloto_skin_noflash.yaml', 'w').write(t)
print('ok', 'enable_flash: False' in m, 'piloto_skin_noflash' in t)
