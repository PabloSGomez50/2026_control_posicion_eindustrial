# Compilación de la aplicación

Esta guía explica cómo generar un ejecutable independiente de `control_app.py` usando PyInstaller.

PyInstaller no compila de forma cruzada: el ejecutable debe generarse en el mismo sistema operativo (y arquitectura) en el que se va a ejecutar.

## Requisitos generales

- Python 3.13 o superior.
- `uv` instalado (recomendado, ya que el proyecto usa `pyproject.toml` y `uv.lock`), o `pip` con entorno virtual.

Todos los comandos se ejecutan dentro de la carpeta `app_python/`.

---

## Linux

### Preparación

```bash
cd app_python
uv sync
```

### Compilación

```bash
uv run --with pyinstaller pyinstaller --onefile --windowed --clean --name control-posicion control_app.py
```

El ejecutable queda en `dist/control-posicion`.

### Notas para Linux

- Para acceder a puertos serie (`/dev/ttyUSB*`, `/dev/ttyACM*`) sin permisos de administrador, el usuario debe pertenecer al grupo `dialout` (Debian/Ubuntu/Fedora) o `uucp` (Arch):
  ```bash
  sudo usermod -aG dialout $USER
  ```
  Luego cerrar sesión y volver a iniciarla.
- En distribuciones mínimas pueden ser necesarias librerías base de Qt/X11 (por ejemplo `libxcb-xinerama0`, `libxcb-cursor0`, `libgl1`).

---

## Windows

### Preparación

Abrir PowerShell o CMD en la carpeta del proyecto:

```powershell
cd app_python
uv sync
```

### Compilación

```powershell
uv run --with pyinstaller pyinstaller --onefile --windowed --clean --name control-posicion control_app.py
```

El ejecutable queda en `dist\control-posicion.exe`.

### Notas para Windows

- Si el microcontrolador no aparece en el selector de puertos, instalar el driver correspondiente del puente USB-UART (por ejemplo CP210x o CH340).
- Si Windows Defender bloquea el ejecutable sin firma digital, permitir la ejecución o excluir la carpeta `dist\`.

---

## macOS

### Preparación

Asegurarse de tener instaladas las herramientas de línea de comandos (`xcode-select --install`) y luego sincronizar dependencias:

```bash
cd app_python
uv sync
```

### Compilación

En macOS se recomienda compilar en modo directorio (`--onedir`) para generar un paquete `.app` nativo y de arranque más rápido:

```bash
uv run --with pyinstaller pyinstaller --onedir --windowed --clean --name control-posicion control_app.py
```

La aplicación queda en `dist/control-posicion.app`.

### Notas para macOS

- La arquitectura del ejecutable (`arm64` en Apple Silicon o `x86_64` en Intel) corresponde a la máquina donde se compila.
- Si macOS advierte que la aplicación proviene de un desarrollador no identificado, abrirla con clic derecho y seleccionar "Abrir".

---

## Alternativa sin `uv` (usando `venv` y `pip`)

En cualquier sistema operativo, si no se usa `uv`:

```bash
cd app_python
python -m venv .venv
```

Activar el entorno virtual:

- Linux / macOS: `source .venv/bin/activate`
- Windows (PowerShell): `.venv\Scripts\Activate.ps1`

Instalar dependencias y compilar:

```bash
pip install numpy pyqt5 pyqtgraph pyserial pyinstaller
pyinstaller --onefile --windowed --clean --name control-posicion control_app.py
```

En macOS reemplazar `--onefile` por `--onedir` si se prefiere el paquete `.app`.
