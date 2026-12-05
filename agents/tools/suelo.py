# Suelo de los recorridos, en coordenadas glTF (Y arriba, metros; el personaje sale del origen mirando a +Z).
#   import sys; sys.path.insert(0, '../herramientas'); import suelo
#   suelo.altura('escalera', x, z)  -> altura del suelo (y) en ese punto; acepta números o arrays de numpy
#   suelo.RECORRIDOS[nombre]        -> descripción, meta (x, y, z) y camino
# Ground height for each route in glTF coordinates (Y up, meters, start at origin facing +Z).
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import terreno_interno as _t

def altura(nombre, x, z):
    """Altura del suelo (y, glTF) en (x, z). glTF (x, z) = Blender (x, -y)."""
    return _t.altura(_t.suelo_de(nombre), np.asarray(x, float), -np.asarray(z, float))

RECORRIDOS = {
    'recto': {'descripcion': 'suelo plano; recto 10 m de (0,0,0) a la meta', 'meta': (0.0, 0.0, 10.0)},
    'giro': {'descripcion': 'suelo plano; 4 m recto por +Z, curva de 90° a la derecha del personaje (hacia -X) con ~1 m de radio, y 4 m recto por -X', 'meta': (-5.0, 0.0, 5.0)},
    'rampa': {'descripcion': 'recto por +Z: 2 m llano, sube 3 m a 10°, meseta de 1 m (y = 0,529), baja 3 m a 10°, llano hasta z = 10', 'meta': (0.0, 0.0, 10.0)},
    'escalera': {'descripcion': 'recto por +Z: 2 m llano, 6 peldaños de subida (huella 0,30 m, contrahuella 0,15 m) desde z = 2, descansillo a y = 0,90 de z = 3,8 a 4,8, 6 peldaños de bajada hasta z = 6,6, llano hasta z = 10', 'meta': (0.0, 0.0, 10.0)},
    'irregular': {'descripcion': 'recto por +Z sobre un campo de alturas suave de ±8 cm (longitud de onda ~0,5 m); el primer metro es llano', 'meta': (0.0, float(altura('irregular', 0.0, 10.0)), 10.0)},
}
