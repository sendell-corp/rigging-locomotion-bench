// Contraste · núcleo (paso 1): formato de mecanismo, validación y escena sobre Jolt.
export * from './tipos.ts';
export { validarMecanismo, validarSolver, DescripcionInvalida, TOL } from './validar.ts';
export { Escena, cargarJolt, pose, type J, type JoltInterno } from './escena.ts';
