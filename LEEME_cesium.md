# Primera aproximación de prueba con CesiumJS

## Archivos (todos en la misma carpeta)
- `approach_gen.py`: genera la trayectoria, las etiquetas y las poses de cámara; también hace el overlay y el vídeo.
- `serve_capture.py`: servidor local que sirve la página y guarda los frames en disco.
- `cesium_render.html`: página CesiumJS para marcar la pista, previsualizar y renderizar.
- `prueba_cesium.json`: configuración de la prueba: aproximación estable desde 1 km, recogida, toma y 500 m de carrera por la pista; 30 fps, 1920x1080.

## 0. Requisitos (una vez)
1. Python 3.9+: `pip install numpy opencv-python`
2. Chrome o Edge actualizado.
3. Cuenta gratuita en https://ion.cesium.com → *Access Tokens* → copia el *Default token*.
   (El plan Community es para uso personal o no comercial. Si es comercial, usa la opción
   "Google Map Tiles API" con tu propia clave y facturación.)
4. Opcional: ffmpeg en el PATH (si no está, el vídeo se hace con OpenCV).

## 1. Marcar las esquinas de la pista (≈5 min)
```
python serve_capture.py --run runs/cesium_01
```
1. Abre http://localhost:8000
2. Fuente: *Cesium ion: Google Photorealistic 3D Tiles*. Pega el token y pulsa **Cargar**.
3. Escribe las coordenadas aproximadas del aeropuerto en "Ir" (lat, lon) y pulsa **Ir**.
4. Acércate a la cabecera por la que vas a aterrizar (rueda: zoom; clic izquierdo y arrastrar: mover;
   clic derecho o Ctrl+arrastrar: inclinar).
5. Pulsa **Activar marcado** y haz clic en las 4 esquinas, mirando en el sentido del aterrizaje:
   **1 umbral-izquierda, 2 umbral-derecha, 3 fondo-derecha, 4 fondo-izquierda**.
   Para las esquinas del fondo tendrás que desplazarte hasta el otro extremo de la pista.
   Si fallas una, pulsa **Deshacer**.
6. Pulsa **Copiar JSON** y pega la lista `corners_llh` en `prueba_cesium.json`, sustituyendo `null`.
7. Para el servidor (Ctrl+C).

> Marca las esquinas en la misma fuente con la que vas a renderizar. La altura de Google
> 3D Tiles y la de World Terrain no coinciden.

## 2. Generar trayectoria, etiquetas y poses
```
python approach_gen.py plan --config prueba_cesium.json --out runs/cesium_01 --preview
```
Comprueba en la salida que el rumbo y la longitud de la pista son correctos.
`preview.mp4` muestra la pista esquemática y sirve para revisar la trayectoria.

## 3. Renderizar
```
python serve_capture.py --run runs/cesium_01
```
1. Abre http://localhost:8000 con el zoom del navegador al **100%** y pulsa **Cargar** de nuevo. A 1920x1080 el visor es más ancho que la ventana: el panel queda a la derecha y tendrás que desplazarte para verlo; es normal y no afecta al render.
2. Mueve el deslizador **Frame**: la cruz rosa (Cesium) y el polígono verde (etiquetas) deben
   caer sobre las esquinas reales de la pista. Si no coinciden, revisa el orden de las esquinas.
3. Para un primer intento rápido, renderiza desde 0 hasta 50 y comprueba el resultado.
4. Luego pon el rango completo y pulsa **Renderizar**. La pestaña debe quedarse en primer plano.
   Los frames se guardan en `runs/cesium_01/cesium_frames/`. Si lo paras, al volver a pulsar
   continúa (opción "Saltar frames ya guardados").

Tiempo orientativo: entre 0,5 y 3 s por frame según la conexión; unos 920 frames en la prueba (31 s de vídeo).

## 4. Verificar y montar el vídeo
```
python approach_gen.py overlay --out runs/cesium_01 --frames cesium_frames --labels labels_plan.csv
python approach_gen.py video   --out runs/cesium_01 --frames cesium_frames --config prueba_cesium.json
python approach_gen.py video   --out runs/cesium_01 --frames cesium_frames --overlay --config prueba_cesium.json
```

## Ground truth
- `labels_plan.csv`: una fila por frame con la fase (aproximacion / recogida / carrera), la pose,
  la distancia al umbral (negativa = ya sobre la pista), la altura sobre la pista, las desviaciones,
  las 4 esquinas en píxeles (vacías si quedan detrás de la cámara), el polígono visible de la pista
  recortado a la imagen (`visible_poly`), su bounding box y si toda la pista es visible.
  Como Cesium coloca la cámara exactamente en la pose planificada, estas etiquetas valen tal cual.
- `meta.json`: matriz K, tamaño de imagen, esquinas y convenciones.

## Ajustes útiles
- Más trayectorias: `--seed 2`, `--seed 3`… con una carpeta `--out` distinta cada vez.
- Aproximación completa: en el JSON, `"start_dist_m": 7400`.
- Más o menos balanceo: `lateral_dev_m`, `vertical_dev_m`, `crab_deg`, `roll_deg` y `noise_period_s`
  (periodos más largos = movimientos más suaves). Todo el ruido se anula al llegar a la toma.
- Toma y carrera: `flare_height_m`, `flare_float_m`, `eye_height_m` (altura de la cámara en el suelo),
  `rollout_m` (0 = acaba en la toma) y `rollout_end_speed_mps`.
- Más nitidez: baja *Calidad (SSE)* a 2 (más lento). Para ir más rápido, súbelo a 8.
- Hora del día: campo *Hora UTC*. Afecta sobre todo a World Terrain; en Google 3D Tiles
  la iluminación viene horneada en las texturas.
- Atribución: si publicas imágenes generadas con datos de Google o Cesium, incluye sus
  créditos (son los que se ven abajo en el visor).

## Problemas típicos
- **"Error al cargar la fuente"**: el token es incorrecto o el asset no está disponible en tu cuenta.
  Prueba con *World Terrain + imagen Bing*.
- **Etiquetas desplazadas**: el zoom del navegador no está al 100% o hay un aviso de buffer en el log.
- **Frames borrosos o con huecos**: la carga de tiles no terminó (el log cuenta los *timeouts*).
  Baja la velocidad de red de otras aplicaciones o vuelve a renderizar esos frames.
