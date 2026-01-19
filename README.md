# fim_occ_datahandler

The __fim occ datahandler__ is a python package that maps a FIM graph representation to OpenCascade objects. It is meant to be used with the [fim-based RTDE control](https://github.com/martsle/fim-based_RTDE_control?tab=readme-ov-file). To use this package, modify the pyproject.toml file in the RTDE repository and add fimocc as a dependency.

To use this package, pythonocc must be available on your machine.
Please refer to the [pythonocc-core repository](https://github.com/tpaviot/pythonocc-core/blob/master/INSTALL.md) for instructions. The module has been succesfully tested for Python 3.12.7 and 3.14.2 using OpenCascade 7.9.3.
After following the instructions to compile pythonocc, the path to the pythonocc install folder must be added via __occ.pth__ file in the virtual environments site-packages folder.

## Standalone

For testing, best use uv package management -> [https://docs.astral.sh/uv/getting-started/installation/](https://docs.astral.sh/uv/getting-started/installation/)

for installing all required packages just run `uv sync`\
-> uv will install a virtual environment in .venv

before running the script, create ".env" file and add all necessary environment variables (refer to ".envTEMPLATE", but change any "\<user value\>" placeholder)
