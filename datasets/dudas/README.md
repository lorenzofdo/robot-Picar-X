# Casos dudosos

El banco genera JPEG sintéticos sin personas para probar la lógica de decisión
con manchas, sombras, reflejos, papeles planos, juntas y cables representados
por etiquetas de prueba. No sustituye fotografías del aula.

Para añadir una foto real: comprobar que no contiene personas ni datos privados,
guardarla fuera de Git en `datos/dudas/`, anotar si debe marcarse y si el robot
puede seguir, y ejecutar `tools/banco_dudas.py`. Los umbrales no se modifican
desde este banco: cualquier propuesta se revisa en la integración H4.
