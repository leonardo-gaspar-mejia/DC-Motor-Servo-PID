<<<<<<< HEAD
# DC Motor Servo PID

Sistema de control de posición de un motor DC mediante un ESP32, utilizando un controlador PID digital y un encoder incremental en cuadratura. El proyecto integra firmware para el control del motor y una aplicación de escritorio para supervisar y enviar comandos desde una computadora.

## Descripción del proyecto

Proyecto universitario desarrollado en equipo, cuyo objetivo fue implementar un sistema de posicionamiento de lazo cerrado a partir de un motor DC.

El sistema utiliza un ESP32 para realizar la lectura del encoder, calcular la acción de control mediante un controlador PID y generar trayectorias de referencia. Una aplicación de escritorio desarrollada en Python permite configurar movimientos, establecer comunicación serial con el microcontrolador y visualizar el comportamiento del sistema en tiempo real.

El desarrollo del software, tanto del firmware como de la aplicación de escritorio, estuvo a cargo de Leonardo Andrey Gaspar Mejía.

## Características principales

- Control digital de posición mediante PID incremental.
- Lectura de encoder incremental en cuadratura X4 mediante interrupciones.
- Ejecución del lazo de control a una frecuencia de 100 Hz.
- Generación de trayectorias de referencia:
  - Escalón.
  - Lineal.
  - Cúbica.
- Comunicación serial bidireccional entre el ESP32 y la computadora.
- Protocolo de comunicación con handshake, confirmaciones y manejo de errores.
- Visualización en tiempo real de la posición de referencia y la posición medida.
- Interfaz gráfica para configurar y supervisar los movimientos del motor.

## Tecnologías utilizadas

**Firmware**
- C/C++.
- ESP32.
- Arduino IDE.

**Aplicación de escritorio**
- Python.
- PySide6.
- PyQtGraph.

**Comunicación**
- Comunicación serial entre microcontrolador y computadora.

## Estructura del repositorio

```text
DC-Motor-Servo-PID/
│
├── firmware/
│   └── ESP32/
│       └── ServoPID/
│           └── ServoPID.ino
│
├── app/
│   ├── app/
│   ├── run.py
│   └── requirements.txt
│
├── README.md
└── .gitignore
```

## Instalación y ejecución

### 1. Firmware ESP32

1. Abrir Arduino IDE.
2. Abrir el archivo principal `ServoPID.ino` ubicado en `firmware/ESP32/ServoPID/`.
3. Seleccionar la placa ESP32 correspondiente.
4. Verificar la configuración de conexión y los componentes del sistema.
5. Compilar y cargar el programa en el microcontrolador.

### 2. Aplicación de escritorio

Se requiere Python 3.10 o superior.

Crear un entorno virtual desde la carpeta `app/`:

```bash
python -m venv .venv
```

Activar el entorno virtual en Windows:

```powershell
.venv\Scripts\activate
```

Instalar las dependencias:

```bash
python -m pip install -r requirements.txt
```

Ejecutar la aplicación:

```bash
python run.py
```

## Funcionamiento general

El sistema se divide en dos componentes principales:

**ESP32 — Control del motor**

Se encarga de adquirir la información del encoder, generar la referencia de movimiento y ejecutar el controlador PID para regular la posición del motor. También gestiona la comunicación serial con la computadora.

**Aplicación de escritorio — Supervisión y operación**

Permite establecer la comunicación con el ESP32, configurar los movimientos y visualizar gráficamente la referencia y la posición medida durante la ejecución.

## Autoría y colaboración

Proyecto universitario desarrollado en equipo.

**Desarrollo de software y programación:**
Leonardo Andrey Gaspar Mejía.

El trabajo de programación comprendió la implementación del firmware del ESP32 y el desarrollo de la aplicación de escritorio en Python.

## Estado del proyecto

Proyecto académico funcional. El repositorio documenta la implementación de control digital de posición y la integración entre un sistema embebido y una aplicación de supervisión.
