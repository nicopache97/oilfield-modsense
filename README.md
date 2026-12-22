# Pozo 1410S — Laboratorio educativo Modbus

Simulador local de un gateway **Emerson Wireless 1410S con antena 781S**, orientado a aprender Modbus y a visualizar variables típicas de una instalación petrolera **sin necesidad de instrumentos, gateways, cables ni otro hardware externo**.

El proyecto combina servidores **Modbus RTU y Modbus TCP**, una simulación de proceso y una interfaz web local. Permite observar cómo un cliente —por ejemplo, **Open ModScan**— consulta registros, interpreta valores de 32 bits, escribe variables y recibe respuestas cuando un punto está disponible o fuera del mapa. Ambos transportes comparten exactamente el mismo mapa de sensores.

> **Propósito educativo:** este proyecto no es el firmware de Emerson, no implementa WirelessHART y no debe utilizarse para operar equipos reales, funciones de seguridad o procesos productivos.

## Objetivos de aprendizaje

El laboratorio está pensado para practicar y comprender:

- La relación entre cliente/maestro y servidor/esclavo.
- El modelo de datos Modbus: coils, discrete inputs, input registers y holding registers.
- Las funciones `FC03`, `FC04`, `FC06` y `FC16`.
- La numeración de registros con base 0 y base 1.
- La representación de valores de ingeniería como `float IEEE-754` de 32 bits.
- El orden de las dos palabras de 16 bits que componen un float.
- La lectura de registros sin mapear y el efecto de desconectar un instrumento.
- Las diferencias entre Modbus TCP y Modbus RTU.
- La supervisión de presión, temperatura, caudal, nivel, vibración y otras variables de planta.

Todo se ejecuta localmente. La página web sirve como panel de control y como ayuda visual para relacionar el valor de ingeniería con sus registros y palabras hexadecimales.

## Qué incluye

- Selector de modo **Modbus RTU / Modbus TCP** en la interfaz.
- Arranque predeterminado en **RTU, COM6, 9600, 8N1**, Device ID `1`.
- Configuración RTU de puerto, velocidad, bits de datos, paridad, bits de parada y esclavo.
- Última configuración válida guardada en `modbus_config.json` y recuperada al reiniciar.
- Detección de puertos COM disponibles y mensajes de error sin cerrar la interfaz.
- Servidor **Modbus TCP** en `127.0.0.1`.
- Puerto `502`, con fallback automático a `1502` si el primero no está disponible.
- `Device ID` / `Unit ID`: `1`.
- Interfaz web local con estética minimalista.
- **23 variables de proceso y cálculo** asociadas a un pozo y sus facilidades.
- Dos variables conectadas al inicio:
  - `WHP-3051.PV`: presión de cabeza de pozo, en `20000`.
  - `WHT-648.PV`: temperatura de cabeza, en `20016`.
- El resto de los sensores inicia apagado y fuera del mapa.
- Modal informativo para cada sensor, con su función en planta, instalación conceptual y parámetros de lectura.
- Conexión y desconexión individual de sensores.
- Edición de valores mediante slider o entrada numérica.
- Registro visible de los llamados Modbus recibidos.
- Variables booleanas, diagnóstico `SYSTEM_DIAG` y valores de prueba.
- Simulación de ESD, discretos Rosemount 702 y orden de palabras configurable.

Cuando un sensor está apagado, sus registros no se publican y una lectura devuelve palabras en cero. Esto permite experimentar con mapas parciales sin modificar físicamente ninguna conexión.

## Modbus TCP y Modbus RTU

Las dos variantes comparten el modelo de registros y las funciones principales. Cambian el transporte, la trama y la configuración necesaria para comunicarse.

| Aspecto | Modbus TCP | Modbus RTU |
|---|---|---|
| Transporte | Ethernet sobre TCP/IP | Enlace serie, habitualmente RS-485 |
| Direccionamiento | IP, puerto y Unit ID | Puerto serie y dirección de esclavo |
| Trama | MBAP + PDU | Dirección + PDU + CRC |
| Integridad | Controles de la pila TCP/IP y Ethernet | CRC incluido en cada trama RTU |
| Configuración típica | IP, puerto `502`, Unit ID | COM, baudios, bits, paridad y stop bits |
| Cliente en este laboratorio | Open ModScan | Open ModScan u otro maestro RTU |
| Hardware para este proyecto | Ninguno | Puerto serie, adaptador USB–RS-485 o un par de puertos COM virtuales |

En ambos casos, el maestro inicia las consultas. Open ModScan actúa como maestro/cliente y este simulador responde como servidor/esclavo.

### Selección y cambio de modo

**La versión actual implementa Modbus RTU y Modbus TCP.** El modo predeterminado es **RTU en COM6**. Desde el panel **Conexión Modbus** se puede cambiar el modo y pulsar **Aplicar y activar**; el transporte anterior se cierra antes de abrir el nuevo.

Para RTU se configuran:

- Puerto `COM` (predeterminado `COM6`).
- Velocidad: `1200` a `115200` baudios (predeterminado `9600`).
- Bits de datos, paridad y bits de parada (predeterminado `8N1`).
- Dirección de esclavo / Device ID (`1` a `247`).

El maestro debe utilizar exactamente los mismos parámetros. Para una prueba local sin hardware se necesita un **par de puertos serie virtuales cruzados**: el simulador abre un extremo y Open ModScan el otro. Un solo COM no puede ser abierto como maestro y esclavo a la vez.

La última configuración que haya iniciado correctamente se guarda en `modbus_config.json`. Si COM6 no existe o está ocupado, la interfaz web permanece disponible para corregir la configuración o cambiar a TCP.

## Requisitos

- Windows.
- Python 3.12 disponible como `python`.
- Un navegador web.
- Open ModScan es opcional, pero recomendado para las prácticas de cliente.

- `pyserial 3.5` para la comunicación serie.
- `pymodbus 3.8.3` para el CRC y las tramas RTU, además de las pruebas con cliente.

Las dependencias quedan declaradas en `requirements.txt`. `iniciar.bat` las instala automáticamente si faltan. Para instalarlas manualmente:

```bash
python -m pip install -r requirements.txt
```

## Puesta en marcha

### Opción 1: archivo de inicio

Ejecutar `iniciar.bat` con doble clic.

El proceso abre la interfaz web y mantiene activos el servidor Modbus y la simulación. Para detenerlo, cerrar la ventana o presionar `Ctrl+C` en su terminal.

### Opción 2: terminal

Desde el directorio del proyecto:

```bash
python server.py
```

La interfaz predeterminada queda disponible en:

```text
http://127.0.0.1:8080
```

También puede iniciarse mediante el script de desarrollo:

```bash
npm run dev
```

Para cambiar el host o el puerto web:

```bash
npm run dev -- --host 127.0.0.1 --port 7100
```

O directamente con Python:

```bash
python server.py --host 127.0.0.1 --port 7100 --no-browser
```

El mensaje de arranque informa el puerto Modbus efectivo y el resultado de la autoprueba.

## Primera práctica con Open ModScan

### 1. Crear la conexión

En **Connection → Connect**, seleccionar:

| Campo | Valor |
|---|---|
| Connect Using | `Remote TCP/IP Server` |
| IP Address | `127.0.0.1` |
| Service Port | `502`, o `1502` si el arranque indicó fallback |

No es necesario configurar baud rate, paridad, word length ni stop bits para TCP/IP.

### 2. Leer la presión de cabeza

En la ventana de polling:

| Campo | Valor recomendado |
|---|---|
| Device ID | `1` |
| Address Base | `1-based` |
| Start Address | `20001` |
| Length | `2` |
| MODBUS Point Type | `03: HOLDING REGISTER` |
| Visualización | Float de 32 bits, palabra alta primero |

Después seleccionar **Resume Polling**.

La dirección `20001` de Open ModScan con base 1 corresponde al offset `20000` utilizado por el mapa. El resultado esperado es un valor cercano a `1850 psi`, con pequeñas variaciones producidas por la simulación.

Si se elige `0-based`, la dirección inicial debe ser `20000`.

### 3. Leer temperatura

| Base de Open ModScan | Start Address | Length | Variable |
|---|---:|---:|---|
| `1-based` | `20017` | `2` | Temperatura de cabeza |
| `0-based` | `20016` | `2` | Temperatura de cabeza |

### 4. Comprobar un sensor apagado

Con base 1, leer `20005`, length `2`. Esa posición corresponde a `CSG-3051.PV`, que inicia desconectado.

La respuesta esperada es:

```text
0x0000 0x0000
```

Desde la interfaz web se puede conectar **Presión de casing** y repetir la lectura. Sin cambiar la consulta, el cliente comenzará a recibir el valor simulado.

## Cómo interpretar un float de 32 bits

Cada holding register contiene 16 bits. Un float de 32 bits necesita dos registros consecutivos.

Por ejemplo, el valor de diagnóstico `SYSTEM_DIAG.CONST_FLOAT` equivale a `12345.0`:

| Concepto | Valor |
|---|---|
| Offset del mapa | `49012` |
| Address con base 1 | `49013` |
| Cantidad | `2` registros |
| Palabra alta | `0x4640` |
| Palabra baja | `0xE400` |
| Float decodificado | `12345.0` |

Con el orden predeterminado, la palabra alta se transmite primero. La opción **Float** de la interfaz permite invertir el orden para comprobar qué sucede cuando cliente y servidor no coinciden.

Si el valor leído no tiene sentido, conviene verificar:

1. Que se estén leyendo exactamente dos registros.
2. Que el cliente esté interpretando un float y no dos enteros.
3. La base de direcciones.
4. El orden de palabras.
5. Que el sensor esté conectado en la interfaz web.

## Escritura de valores

Los valores analógicos conectados pueden modificarse desde la página. También se puede practicar la escritura desde un cliente Modbus:

- `FC06`: escribe un holding register de 16 bits.
- `FC16`: escribe varios registros; es el método recomendado para escribir un float completo.

Para modificar un float con `FC16` se deben enviar juntas sus dos palabras. Escribir una sola palabra con `FC06` cambia únicamente la mitad del valor y puede producir un número diferente al esperado.

Los valores calculados, como corte de agua y GOR, no admiten edición directa desde la interfaz. Los puntos `SYSTEM_DIAG` son de solo lectura.

## Uso de la interfaz web

La pantalla permite:

- Ver qué sensores están publicados y cuántos hay conectados.
- Filtrar por **Todos**, **Conectados** y **Apagados**.
- Abrir el botón **Información** de cada variable.
- Conectar o desconectar un sensor desde su tarjeta o desde el modal.
- Cambiar valores con slider o entrada numérica.
- Pausar y reanudar la simulación.
- Activar o desactivar la ESD de demostración.
- Cambiar el orden de palabras del float.
- Activar NaN ante fallas para observar otra forma de representar datos no válidos.
- Restaurar los dos sensores iniciales.
- Consultar el mapa y los llamados Modbus en tiempo real.

El panel de llamados muestra la función, dirección, cantidad, contenido de la respuesta y acciones realizadas desde la web. Es especialmente útil para asociar una operación visible en Open ModScan con la trama lógica procesada por el servidor.

## Funciones soportadas actualmente

| Función | Uso en el simulador |
|---|---|
| `FC03` | Lectura de holding registers |
| `FC04` | Lectura alternativa del mapa para práctica |
| `FC06` | Escritura de un registro |
| `FC16` | Escritura de múltiples registros |

El mapa Emerson utilizado como referencia publica los booleanos como holding registers con valor `0` o `1`. Por eso, una consulta de coils como `FC01` no es la forma correcta de leer esos puntos en esta demo y genera una excepción de función ilegal.

## Solución de problemas

### `Valid Slave Responses: 0`

- Confirmar que `iniciar.bat` o `server.py` sigan ejecutándose.
- Revisar que el puerto coincida con el informado durante el arranque.
- Seleccionar `03: HOLDING REGISTER`, no `01: COIL STATUS`.
- Pulsar **Resume Polling** si figura `Device polling paused`.
- Verificar `Device ID: 1`.

### Todos los valores aparecen en cero

- Revisar la base 0/base 1.
- Confirmar que el sensor esté conectado.
- Probar primero con presión de cabeza: `20001`, length `2`, base 1.

### El float tiene un valor extraño

- Comprobar el orden de palabras.
- Leer `SYSTEM_DIAG.CONST_FLOAT` en `49013`, base 1, y verificar que decodifique `12345.0`.
- No interpretar cada registro como un entero independiente.

### RTU no recibe pedidos o indica puerto ocupado

- Cerrar Open ModScan u otra aplicación que ya tenga abierto el COM del simulador.
- Confirmar que el maestro use el otro extremo del par virtual o del enlace RS-485.
- Igualar COM, baudios, bits de datos, paridad, stop bits y Device ID.
- Revisar el mensaje del panel **Conexión Modbus** y los llamados registrados.
- Un error de CRC suele indicar parámetros serie distintos, ruido o una trama incompleta.

### El puerto 502 no está disponible

El simulador intenta automáticamente `1502`. La interfaz y el terminal muestran el puerto efectivo; ese mismo puerto debe configurarse en Open ModScan.

## Estructura del proyecto

```text
modbus-test/
├── server.py          # Servidores RTU/TCP, simulación, API y autopruebas
├── iniciar.bat        # Inicio rápido e instalación de dependencias
├── requirements.txt   # pyserial y pymodbus
├── package.json       # Comandos npm run dev / npm start
├── modbus_config.json # Última conexión válida; se crea al aplicarla
├── README.md          # Esta guía
├── tests/             # Verificaciones TCP, RTU, API y persistencia
└── web/
    └── index.html     # Interfaz web local
```

## Verificación

Al arrancar, el servidor ejecuta una autoprueba del transporte seleccionado. La prueba TCP incluye lectura del float de referencia, diagnóstico, escritura `FC16`, lectura posterior, registros sin mapear y respuestas de excepción. La prueba RTU valida trama, float, CRC de respuesta, descarte de CRC inválido y filtrado por dirección de esclavo sin transmitir datos al puerto físico.

También puede comprobarse la sintaxis de Python con:

```bash
python -m py_compile server.py
```

Con la aplicación iniciada en el puerto web `7100`, las pruebas integrales se ejecutan así:

```bash
python tests/integration_check.py http://127.0.0.1:7100
python tests/rtu_socket_check.py
```

La primera prueba cambia entre RTU y TCP, usa un cliente `pymodbus`, valida escrituras y comprueba la persistencia. La segunda crea dos extremos serie virtuales locales y verifica RTU extremo a extremo sin escribir a un COM físico.

## Referencia y límites

La organización del mapa toma como referencia el manual **Emerson Wireless 1410S Gateway and 781S Smart Antenna**, documento `00809-0600-4410`, revisión AD de febrero de 2026:

https://www.emerson.com/is/content/emerson/en/measurement-instrumentation/technical/products/industrial-wireless-technology/documents/manual-emerson-wireless-1410s-gateway-and-781s-smart-antenna.pdf

Los tags, valores y asignaciones de sensores de este proyecto forman una **configuración didáctica**. En un gateway real, el mapa debe configurarse y verificarse en su propia interfaz. El comportamiento del proceso, las alarmas y los diagnósticos están simplificados para facilitar el aprendizaje.

El servidor está pensado para uso local y formativo. No incorpora autenticación, TLS, control de acceso ni las protecciones necesarias para una red industrial productiva.
