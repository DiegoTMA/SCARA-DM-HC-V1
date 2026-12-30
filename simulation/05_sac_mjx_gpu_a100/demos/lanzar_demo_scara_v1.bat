@echo off
cd /d "%~dp0"
echo Iniciando Demo Interactiva 3D SCARA DM-HC V1 (PD vs PD+SAC)...
uv run --with mujoco --with gymnasium --with numpy python demo_interactiva_punto_seleccionable.py
pause
