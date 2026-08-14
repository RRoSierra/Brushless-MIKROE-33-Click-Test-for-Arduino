#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#/****************************************************************************
#*  mcf8316a_configurator.py
#*  Visual FOC Configurator and Real-Time Telemetry Dashboard for Texas Instruments MCF8316A.
#*  Designed for the Brushless 33 Click Board with Arduino Nano Bridge.
#*  Developed as a direct pass-through companion application.
#****************************************************************************/

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial
import serial.tools.list_ports
import time
import threading
import json
import os
import math

class MCF8316AConfigurator(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MCF8316A - Visual FOC Driver Configurator & Dashboard")
        self.geometry("1100x820")
        self.minsize(1000, 750)
        
        # Estilos visuales
        self.style = ttk.Style(self)
        self.style.theme_use("clam")
        
        # Configurar colores corporativos profesionales (Estilo TI / Clean Light Industrial)
        self.bg_color = "#f2f4f7"
        self.card_color = "#ffffff"
        self.accent_color = "#cc0000"  # Rojo TI
        self.text_color = "#1f2937"
        self.subtext_color = "#6b7280"
        self.btn_color = "#e5e7eb"
        self.active_btn_color = "#cc0000"
        
        self.configure(bg=self.bg_color)
        
        # Paletas de colores aplicadas a los componentes de ttk
        self.style.configure(".", background=self.bg_color, foreground=self.text_color)
        self.style.configure("TFrame", background=self.bg_color)
        self.style.configure("TLabel", background=self.bg_color, foreground=self.text_color, font=("Consolas", 10))
        self.style.configure("Card.TFrame", background=self.card_color, relief="solid", borderwidth=1)
        self.style.configure("Card.TLabel", background=self.card_color, foreground=self.text_color)
        self.style.configure("Header.TLabel", font=("Consolas", 14, "bold"), foreground=self.accent_color)
        self.style.configure("Subheader.TLabel", font=("Consolas", 11, "bold"), background=self.card_color, foreground=self.text_color)
        self.style.configure("TButton", font=("Consolas", 10, "bold"), background=self.btn_color, foreground=self.text_color, borderwidth=0)
        self.style.map("TButton", background=[("active", "#d1d5db")])
        self.style.configure("Accent.TButton", font=("Consolas", 10, "bold"), background=self.accent_color, foreground="#ffffff")
        self.style.map("Accent.TButton", background=[("active", "#b91c1c")])

        # Estilos adicionales ttk adaptados al fondo claro (Clean Light Industrial)
        self.style.configure("TCombobox", fieldbackground="#ffffff", background="#e5e7eb", foreground="#1f2937", arrowcolor="#1f2937")
        self.style.map("TCombobox", fieldbackground=[("readonly", "#f8fafc")], background=[("readonly", "#f8fafc")])
        self.style.configure("TEntry", fieldbackground="#ffffff", foreground="#1f2937", insertcolor="#1f2937")
        self.style.configure("TScale", background="#f2f4f7", troughcolor="#d1d5db")
        self.style.configure("TNotebook", background="#f2f4f7")
        self.style.configure("TNotebook.Tab", background="#e5e7eb", foreground="#4b5563")
        self.style.map("TNotebook.Tab", background=[("selected", "#ffffff")], foreground=[("selected", "#1f2937")])
        self.style.configure("TProgressbar", background="#16a34a", troughcolor="#e5e7eb")
        
        # Variables de comunicación
        self.ser = None
        self.serial_connected = False
        self.serial_thread = None
        self.serial_lock = threading.Lock()
        
        # Variables de estado y de calibración
        self.g_duty = 0.0
        self.g_dir = 1
        self.g_brake = False
        self.g_drvoff = False
        self.mpet_running = False
        self.tele_streaming = False
        
        # Buffer de lecturas pendientes
        self.read_buffer = ""
        
        # Historial de telemetría para el osciloscopio en tiempo real (Canvas)
        self.history_len = 200
        self.rpm_history = [0] * self.history_len
        self.v_history = [0.0] * self.history_len
        self.i_history = [0.0] * self.history_len
        
        # Mapa de correspondencia de registros del MCF8316A
        self.REG_ISD_CONFIG      = 0x80
        self.REG_REV_DRV_CONFIG  = 0x82
        self.REG_MOTOR_STARTUP1  = 0x84
        self.REG_MOTOR_STARTUP2  = 0x86
        self.REG_CLOSED_LOOP1    = 0x88
        self.REG_CLOSED_LOOP2    = 0x8A
        self.REG_CLOSED_LOOP3    = 0x8C
        self.REG_CLOSED_LOOP4    = 0x8E
        self.REG_FAULT_CONFIG1   = 0x90
        self.REG_FAULT_CONFIG2   = 0x92
        self.REG_INT_ALGO_1      = 0xA0
        self.REG_INT_ALGO_2      = 0xA2
        self.REG_PIN_CONFIG      = 0xA4
        self.REG_DEVICE_CONFIG1  = 0xA6
        self.REG_DEVICE_CONFIG2  = 0xA8
        self.REG_PERI_CONFIG1    = 0xAA
        self.REG_GD_CONFIG1      = 0xAC
        self.REG_GD_CONFIG2      = 0xAE
        self.REG_ALGO_CTRL1      = 0xEC
        self.REG_ALGO_CTRL2      = 0xEE
        self.REG_ALGORITHM_STATE = 0x210
        self.REG_MTR_PARAMS      = 0xE6
        
        # Tablas lógicas de correspondencia física (según datasheet MCF8316A)
        self.current_table = [0.125, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0]
        self.acc_table = [
            0.5, 1.0, 2.5, 5.0, 7.5, 10.0, 20.0, 40.0, 60.0, 80.0,
            100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 700.0, 800.0, 900.0, 1000.0,
            2000.0, 4000.0, 6000.0, 8000.0, 10000.0, 20000.0, 30000.0, 40000.0, 50000.0, 60000.0,
            70000.0, 999999.0
        ]
        
        # Crear la estructura principal de la aplicación
        self.build_gui()
        
        # Escanear puertos seriales disponibles al iniciar
        self.scan_serial_ports()
        
        # Lanzar bucle de actualización periódica de telemetría (10 Hz)
        self.update_telemetry_loop()

    def build_gui(self):
        # 1. Panel Superior: Conexión y Controladores de Hardware Críticos
        top_panel = ttk.Frame(self, style="TFrame")
        top_panel.pack(side="top", fill="x", padx=10, pady=10)
        
        # Tarjeta de Conexión
        conn_card = ttk.Frame(top_panel, style="Card.TFrame", padding=10)
        conn_card.pack(side="left", fill="y", padx=(0, 5))
        
        ttk.Label(conn_card, text="CONEXIÓN SERIAL NANO BRIDGE", style="Subheader.TLabel").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0,5))
        ttk.Label(conn_card, text="Puerto:", style="Card.TLabel").grid(row=1, column=0, sticky="w")
        self.combo_ports = ttk.Combobox(conn_card, width=12, state="readonly")
        self.combo_ports.grid(row=1, column=1, padx=5)
        
        self.btn_connect = ttk.Button(conn_card, text="CONECTAR", width=12, command=self.toggle_connection)
        self.btn_connect.grid(row=1, column=2, padx=5)
        
        self.lbl_status = ttk.Label(conn_card, text="BRIDGE: OFFLINE", foreground="#dc2626", font=("Consolas", 10, "bold"), style="Card.TLabel")
        self.lbl_status.grid(row=2, column=0, columnspan=3, sticky="w", pady=(5,0))
        
        # Tarjeta de Controles Rápidos de Hardware (Eje del Motor, Freno, Tracción)
        hw_card = ttk.Frame(top_panel, style="Card.TFrame", padding=10)
        hw_card.pack(side="left", fill="both", expand=True, padx=5)
        
        ttk.Label(hw_card, text="CONTROL DE HARDWARE DIRECTO", style="Subheader.TLabel").grid(row=0, column=0, columnspan=6, sticky="w", pady=(0,5))
        
        self.btn_power = ttk.Button(hw_card, text="ARRANCAR PWM", width=14, command=self.toggle_motor_power)
        self.btn_power.grid(row=1, column=0, padx=5, pady=2)
        
        self.btn_dir_toggle = ttk.Button(hw_card, text="GIRO: CW", width=12, command=self.toggle_direction)
        self.btn_dir_toggle.grid(row=1, column=1, padx=5, pady=2)
        
        self.btn_brake_toggle = ttk.Button(hw_card, text="FRENO: OFF", width=14, command=self.toggle_brake)
        self.btn_brake_toggle.grid(row=1, column=2, padx=5, pady=2)
        
        self.btn_drvoff_toggle = ttk.Button(hw_card, text="H-BRIDGE: EN", width=14, command=self.toggle_drvoff)
        self.btn_drvoff_toggle.grid(row=1, column=3, padx=5, pady=2)
        
        ttk.Label(hw_card, text="Duty PWM:", style="Card.TLabel").grid(row=1, column=4, padx=5, sticky="e")
        self.slider_duty = ttk.Scale(hw_card, from_=0, to=100, orient="horizontal", length=120, command=self.on_slider_duty_changed)
        self.slider_duty.grid(row=1, column=5, padx=5)
        self.lbl_slider_val = ttk.Label(hw_card, text="0.0%", style="Card.TLabel")
        self.lbl_slider_val.grid(row=2, column=5, sticky="n")
        
        # 2. Área Central: Pestañas de Ajuste FOC y Telemetría
        self.notebook = ttk.Notebook(self)
        self.notebook.pack(side="top", fill="both", expand=True, padx=10, pady=(0,10))
        
        # Crear Pestañas
        self.tab_tele = ttk.Frame(self.notebook, style="TFrame")
        self.tab_foc_tuning = ttk.Frame(self.notebook, style="TFrame")
        self.tab_startup_ramps = ttk.Frame(self.notebook, style="TFrame")
        self.tab_mpet_wizard = ttk.Frame(self.notebook, style="TFrame")
        self.tab_protections = ttk.Frame(self.notebook, style="TFrame")
        self.tab_register_console = ttk.Frame(self.notebook, style="TFrame")
        
        self.notebook.add(self.tab_tele, text=" TELEMETRÍA Y CONTROL ")
        self.notebook.add(self.tab_foc_tuning, text=" AJUSTES VECTORIALES FOC ")
        self.notebook.add(self.tab_startup_ramps, text=" ARRANQUE Y RAMPAS ")
        self.notebook.add(self.tab_mpet_wizard, text=" CALIBRACIÓN MPET ")
        self.notebook.add(self.tab_protections, text=" PROTECCIONES Y SEGURIDAD ")
        self.notebook.add(self.tab_register_console, text=" REGISTROS Y CONSOLA ")
        
        self.build_tab_telemetry()
        self.build_tab_foc_tuning()
        self.build_tab_startup_ramps()
        self.build_tab_mpet_wizard()
        self.build_tab_protections()
        self.build_tab_register_console()

    # PESTAÑA 1: TELEMETRÍA Y CONTROL DE OSCILOSCOPIO
    def build_tab_telemetry(self):
        panel = ttk.Frame(self.tab_tele, padding=10)
        panel.pack(fill="both", expand=True)
        
        # División: Izquierda (Indicadores de Aguja digitales), Derecha (Osciloscopio)
        left_indicator = ttk.Frame(panel, style="TFrame")
        left_indicator.pack(side="left", fill="y", padx=(0, 10))
        
        # Caja de Telemetría Dinámica de Alta Precisión
        tel_card = ttk.Frame(left_indicator, style="Card.TFrame", padding=15, width=280)
        tel_card.pack(fill="both", expand=True)
        
        ttk.Label(tel_card, text="DASHBOARD DE TELEMETRÍA", style="Subheader.TLabel").pack(anchor="w", pady=(0,10))
        
        # Velocidad RPM
        self.lbl_tele_rpm = tk.Label(tel_card, text="0", font=("Consolas", 32, "bold"), fg="#16a34a", bg=self.card_color)
        self.lbl_tele_rpm.pack(pady=5)
        ttk.Label(tel_card, text="RPM Mecánicas del Eje", font=("Consolas", 9), style="Card.TLabel").pack(pady=(0,15))
        
        # Voltaje Vm
        self.lbl_tele_vm = tk.Label(tel_card, text="0.00 V", font=("Consolas", 22, "bold"), fg="#1f2937", bg=self.card_color)
        self.lbl_tele_vm.pack(pady=5)
        ttk.Label(tel_card, text="Voltaje de Entrada Vm", font=("Consolas", 9), style="Card.TLabel").pack(pady=(0,15))
        
        # Corriente de Bus Ibus
        self.lbl_tele_ibus = tk.Label(tel_card, text="0 mA", font=("Consolas", 22, "bold"), fg="#1f2937", bg=self.card_color)
        self.lbl_tele_ibus.pack(pady=5)
        ttk.Label(tel_card, text="Consumo de Corriente", font=("Consolas", 9), style="Card.TLabel").pack(pady=(0,15))
        
        # Lazo Lógico / Estado de Operación FOC
        self.lbl_tele_state = tk.Label(tel_card, text="MOTOR_IDLE", font=("Consolas", 11, "bold"), fg=self.accent_color, bg=self.card_color)
        self.lbl_tele_state.pack(pady=5)
        ttk.Label(tel_card, text="Estado de Algoritmo Activo", font=("Consolas", 9), style="Card.TLabel").pack(pady=(0,10))
        
        # Lado Derecho: Osciloscopio en tiempo real dibujado por Canvas
        right_graph = ttk.Frame(panel, style="Card.TFrame", padding=10)
        right_graph.pack(side="right", fill="both", expand=True)
        
        ttk.Label(right_graph, text="OSCILOSCOPIO GRÁFICO EN TIEMPO REAL (HISTORIAL)", style="Subheader.TLabel").pack(anchor="w", pady=(0,5))
        
        self.scope_canvas = tk.Canvas(right_graph, bg="#fafbfc", highlightthickness=1, highlightbackground="#cbd5e1")
        self.scope_canvas.pack(fill="both", expand=True)
        
        # Botón para activar el muestreo de datos continuo
        self.btn_stream = ttk.Button(right_graph, text="PAUSAR OSCILOSCOPIO", command=self.toggle_scope_stream)
        self.btn_stream.pack(side="right", pady=5)
        self.tele_streaming = True

    # PESTAÑA 2: AJUSTES VECTORIALES FOC (RESISTENCIA, INDUCTANCIA, KE Y PI LAZOS)
    def build_tab_foc_tuning(self):
        panel = ttk.Frame(self.tab_foc_tuning, padding=10)
        panel.pack(fill="both", expand=True)
        
        # Lado Izquierdo: Constantes Eléctricas del Motor
        left_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        left_box.pack(side="left", fill="both", expand=True, padx=(0, 5))
        
        ttk.Label(left_box, text="SINTONIZACIÓN DE CONSTANTES DEL MOTOR", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # Resistencia R
        ttk.Label(left_box, text="Resistencia de Fase ($R_{PH}$):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.scale_res = ttk.Scale(left_box, from_=1, to=255, orient="horizontal", command=self.on_res_scale_changed)
        self.scale_res.pack(fill="x", pady=2)
        self.lbl_res_val = ttk.Label(left_box, text="Código: 0x4D (~~ 0.210 Ohm)", style="Card.TLabel")
        self.lbl_res_val.pack(anchor="e", pady=(0,10))
        self.scale_res.set(0x4D) # Default medido 0.2116 Ohm
        
        # Inductancia L
        ttk.Label(left_box, text="Inductancia de Fase ($L_{PH}$):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.scale_ind = ttk.Scale(left_box, from_=1, to=255, orient="horizontal", command=self.on_ind_scale_changed)
        self.scale_ind.pack(fill="x", pady=2)
        self.lbl_ind_val = ttk.Label(left_box, text="Código: 0x08 (~~ 0.013 mH)", style="Card.TLabel")
        self.lbl_ind_val.pack(anchor="e", pady=(0,10))
        self.scale_ind.set(0x08) # Default medido 0.013 mH
        
        # Constante Ke (Back-EMF)
        ttk.Label(left_box, text="Constante de Back-EMF ($K_t$):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.scale_bemf = ttk.Scale(left_box, from_=1, to=255, orient="horizontal", command=self.on_bemf_scale_changed)
        self.scale_bemf.pack(fill="x", pady=2)
        self.lbl_bemf_val = ttk.Label(left_box, text="Código: 0x21 (~~ 5.60 mV/Hz)", style="Card.TLabel")
        self.lbl_bemf_val.pack(anchor="e", pady=(0,15))
        self.scale_bemf.set(0x21) # Default medido 5.54 mV/Hz
        
        # Botón para inyectar estos parámetros manuales a las bobinas
        btn_apply_manual = ttk.Button(left_box, text="INYECTAR COEFICIENTES R/L/Ke A SHADOW RAM", command=self.apply_manual_motor_params)
        btn_apply_manual.pack(fill="x", pady=5)
        
        # Lado Derecho: Constantes de los Lazos de Controladores PI
        right_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        right_box.pack(side="right", fill="both", expand=True, padx=(5, 0))
        
        ttk.Label(right_box, text="SINTONIZACIÓN DE CONTROLADORES PI", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # Control de Velocidad Kp/Ki
        ttk.Label(right_box, text="Lazo de Velocidad - Ganancia Kp:", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_spd_kp = ttk.Entry(right_box, font=("Consolas", 10))
        self.entry_spd_kp.insert(0, "0.05")
        self.entry_spd_kp.pack(fill="x", pady=2)
        
        ttk.Label(right_box, text="Lazo de Velocidad - Ganancia Ki:", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_spd_ki = ttk.Entry(right_box, font=("Consolas", 10))
        self.entry_spd_ki.insert(0, "0.1")
        self.entry_spd_ki.pack(fill="x", pady=(2, 10))
        
        # Control de Corriente Kp/Ki
        ttk.Label(right_box, text="Lazo de Corriente - Ganancia Kp (0 = Auto):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_cur_kp = ttk.Entry(right_box, font=("Consolas", 10))
        self.entry_cur_kp.insert(0, "1.5")
        self.entry_cur_kp.pack(fill="x", pady=2)
        
        ttk.Label(right_box, text="Lazo de Corriente - Ganancia Ki (0 = Auto):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_cur_ki = ttk.Entry(right_box, font=("Consolas", 10))
        self.entry_cur_ki.insert(0, "0.4")
        self.entry_cur_ki.pack(fill="x", pady=(2, 15))
        
        btn_apply_pi = ttk.Button(right_box, text="SINTONIZAR CONTROLADORES PI", command=self.apply_pi_gains)
        right_box.grid_rowconfigure(9, weight=1)
        btn_apply_pi.pack(fill="x", pady=5)

    # PESTAÑA 3: ARRANQUE, VELOCIDADES MÁXIMAS Y RAMPAS
    def build_tab_startup_ramps(self):
        panel = ttk.Frame(self.tab_startup_ramps, padding=10)
        panel.pack(fill="both", expand=True)
        
        left_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        left_box.pack(side="left", fill="both", expand=True, padx=(0, 5))
        
        ttk.Label(left_box, text="CONFIGURACIÓN DE ARRANQUE Y RAMPAS", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # Método de Arranque (MTR_STARTUP)
        ttk.Label(left_box, text="Método de Alineación Inicial:", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_startup = ttk.Combobox(left_box, values=["Align", "Double Align", "IPD (Detección de posición)", "Slow First Cycle"], state="readonly")
        self.combo_startup.set("Align")
        self.combo_startup.pack(fill="x", pady=(2, 10))
        
        # Velocidad Máxima Límite (MAX_SPEED)
        ttk.Label(left_box, text="Velocidad Mecánica Máxima (RPM):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_max_rpm = ttk.Entry(left_box, font=("Consolas", 10))
        self.entry_max_rpm.insert(0, "3000")
        self.entry_max_rpm.pack(fill="x", pady=(2, 10))
        
        # Rampa Abierta A1 y A2
        ttk.Label(left_box, text="Aceleración Lineal Lazo Abierto A1 (Hz/s):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_a1 = ttk.Combobox(left_box, values=["5", "10", "25", "50", "100", "250", "500", "1000"], state="readonly")
        self.combo_a1.set("50")
        self.combo_a1.pack(fill="x", pady=(2, 10))
        
        ttk.Label(left_box, text="Aceleración Cuadrática Lazo Abierto A2 (Hz/s^2):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_a2 = ttk.Combobox(left_box, values=["0.0", "5", "10", "20", "50", "100", "250", "500"], state="readonly")
        self.combo_a2.set("20")
        self.combo_a2.pack(fill="x", pady=(2, 15))
        
        # Lado Derecho: Rampas de Lazo Cerrado y Transiciones FOC
        right_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        right_box.pack(side="right", fill="both", expand=True, padx=(5, 0))
        
        ttk.Label(right_box, text="RAMPAS DE TRASPASO A CLOSED LOOP", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # Rampa de Lazo Cerrado CL_ACC
        ttk.Label(right_box, text="Rampa Lazo Cerrado Normal CL_ACC (Hz/s):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_cl_acc = ttk.Combobox(right_box, values=["100", "300", "500", "800", "1000", "2000", "4000", "8000", "No limit"], state="readonly")
        self.combo_cl_acc.set("800")
        self.combo_cl_acc.pack(fill="x", pady=(2, 10))
        
        # Rampa de transición CL_SLOW_ACC
        ttk.Label(right_box, text="Rampa Transición Lenta (CL_SLOW_ACC) (Hz/s):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_cl_slow = ttk.Combobox(right_box, values=["10", "20", "50", "100", "200", "500", "1000", "2000"], state="readonly")
        self.combo_cl_slow.set("100")
        self.combo_cl_slow.pack(fill="x", pady=(2, 10))
        
        # Umbral de Traspaso OPN_CL_HANDOFF_THR
        ttk.Label(right_box, text="Umbral de velocidad de Traspaso (% de Max):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_handoff = ttk.Combobox(right_box, values=["5%", "10%", "15%", "20%", "25%", "30%", "35%", "50%"], state="readonly")
        self.combo_handoff.set("10%")
        self.combo_handoff.pack(fill="x", pady=(2, 10))
        
        # Checkbox de auto handoff
        self.var_autohandoff = tk.BooleanVar(value=True)
        self.chk_autohandoff = tk.Checkbutton(right_box, text="Habilitar Handoff Automático", variable=self.var_autohandoff, bg=self.card_color, fg=self.text_color, selectcolor=self.bg_color, font=("Consolas", 10))
        self.chk_autohandoff.pack(anchor="w", pady=(5, 20))
        
        btn_apply_ramps = ttk.Button(right_box, text="CARGAR CONFIGURACIÓN DE RAMPAS", command=self.apply_startup_ramps_cfg)
        btn_apply_ramps.pack(fill="x", pady=5)

    # PESTAÑA 4: ASISTENTE DE CALIBRACIÓN AUTOMÁTICA MPET
    def build_tab_mpet_wizard(self):
        panel = ttk.Frame(self.tab_mpet_wizard, padding=10)
        panel.pack(fill="both", expand=True)
        
        left_instructions = ttk.Frame(panel, style="Card.TFrame", padding=15)
        left_instructions.pack(side="left", fill="both", expand=True, padx=(0, 5))
        
        ttk.Label(left_instructions, text="ASISTENTE DE AUTO-CALIBRACIÓN MPET", style="Subheader.TLabel").pack(anchor="w", pady=(0,10))
        
        instructions_text = (
            "La herramienta MPET permite al chip MCF8316A medir de forma offline\n"
            "las características físicas exactas de tu motor de 930KV.\n\n"
            "Sigue este protocolo estricto de seguridad para evitar fallos:\n"
            "1. DETENER completamente el motor antes de iniciar.\n"
            "2. RETIRAR toda tensión, cuerda, peso o acoplamiento del eje.\n"
            "   El motor debe girar 100% libre.\n"
            "3. Habilitar las casillas de los parámetros que deseas extraer:\n"
            "   (Se recomienda calibrar la terna completa R, L y Ke)."
        )
        
        lbl_inst = ttk.Label(left_instructions, text=instructions_text, justify="left", style="Card.TLabel")
        lbl_inst.pack(anchor="w", pady=(0,15))
        
        # Selección de parámetros a medir (Checkboxes)
        ttk.Label(left_instructions, text="Selección de mediciones:", style="Card.TLabel", font=("Consolas", 10, "bold")).pack(anchor="w", pady=2)
        self.var_mpet_r = tk.BooleanVar(value=True)
        self.chk_mpet_r = tk.Checkbutton(left_instructions, text="Medir Resistencia de bobina (R)", variable=self.var_mpet_r, bg=self.card_color, fg=self.text_color, selectcolor=self.bg_color, font=("Consolas", 10))
        self.chk_mpet_r.pack(anchor="w", pady=2)
        
        self.var_mpet_l = tk.BooleanVar(value=True)
        self.chk_mpet_l = tk.Checkbutton(left_instructions, text="Medir Inductancia de bobina (L)", variable=self.var_mpet_l, bg=self.card_color, fg=self.text_color, selectcolor=self.bg_color, font=("Consolas", 10))
        self.chk_mpet_l.pack(anchor="w", pady=2)
        
        self.var_mpet_ke = tk.BooleanVar(value=True)
        self.chk_mpet_ke = tk.Checkbutton(left_instructions, text="Medir Constante Ke (Back-EMF)", variable=self.var_mpet_ke, bg=self.card_color, fg=self.text_color, selectcolor=self.bg_color, font=("Consolas", 10))
        self.chk_mpet_ke.pack(anchor="w", pady=2)
        
        self.var_mpet_shadow = tk.BooleanVar(value=True)
        self.chk_mpet_shadow = tk.Checkbutton(left_instructions, text="Escribir resultados en registros shadow RAM activos", variable=self.var_mpet_shadow, bg=self.card_color, fg=self.text_color, selectcolor=self.bg_color, font=("Consolas", 10))
        self.chk_mpet_shadow.pack(anchor="w", pady=(2, 15))
        
        # Lado Derecho: Estado del MPET y progreso en tiempo real
        right_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        right_box.pack(side="right", fill="both", expand=True, padx=(5, 0))
        
        ttk.Label(right_box, text="PROGRESO DE MEDICIÓN OFFLINE", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # Configuración específica de potencia para el MPET
        ttk.Label(right_box, text="Corriente de arranque de medición MPET:", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_mpet_curr = ttk.Combobox(right_box, values=["1 A", "2 A", "3 A", "4 A", "5 A", "6 A", "7 A", "8 A"], state="readonly")
        self.combo_mpet_curr.set("5 A")
        self.combo_mpet_curr.pack(fill="x", pady=(2, 10))
        
        ttk.Label(right_box, text="Velocidad de rampa de medición MPET:", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_mpet_slew = ttk.Combobox(right_box, values=["0.5 Hz/s", "1 Hz/s", "2 Hz/s", "3 Hz/s", "5 Hz/s", "10 Hz/s"], state="readonly")
        self.combo_mpet_slew.set("2 Hz/s")
        self.combo_mpet_slew.pack(fill="x", pady=(2, 15))
        
        # Botones e indicador de progreso
        self.btn_run_mpet = ttk.Button(right_box, text="DANZAR LA AUTOCALIBRACIÓN (MPET)", style="Accent.TButton", command=self.run_mpet_calibration_wizard)
        self.btn_run_mpet.pack(fill="x", pady=5)
        
        self.progress_mpet = ttk.Progressbar(right_box, orient="horizontal", mode="determinate")
        self.progress_mpet.pack(fill="x", pady=10)
        
        self.lbl_mpet_state = tk.Label(right_box, text="ESPERANDO INICIO...", font=("Consolas", 12, "bold"), fg="#1f2937", bg=self.card_color)
        self.lbl_mpet_state.pack(pady=5)

    # PESTAÑA 5: PROTECCIONES, LIMITACIONES Y SEGURIDAD
    def build_tab_protections(self):
        panel = ttk.Frame(self.tab_protections, padding=10)
        panel.pack(fill="both", expand=True)
        
        left_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        left_box.pack(side="left", fill="both", expand=True, padx=(0, 5))
        
        ttk.Label(left_box, text="SITUACIONES DE CORRIENTE Y LÍMITES", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # ILIMIT (Lazo cerrado)
        ttk.Label(left_box, text="Límite corriente de lazo cerrado (ILIMIT):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_ilim_cl = ttk.Combobox(left_box, values=["1.0 A", "1.5 A", "2.0 A", "2.5 A", "3.0 A", "3.5 A", "4.0 A", "5.0 A", "8.0 A"], state="readonly")
        self.combo_ilim_cl.set("3.0 A")
        self.combo_ilim_cl.pack(fill="x", pady=(2, 10))
        
        # OL_ILIMIT (Lazo abierto)
        ttk.Label(left_box, text="Límite corriente de lazo abierto (OL_ILIMIT):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_ilim_ol = ttk.Combobox(left_box, values=["1.0 A", "1.5 A", "2.0 A", "2.5 A", "3.0 A", "3.5 A", "4.0 A", "5.0 A", "8.0 A"], state="readonly")
        self.combo_ilim_ol.set("2.5 A")
        self.combo_ilim_ol.pack(fill="x", pady=(2, 10))
        
        # LOCK_ILIMIT (ADC)
        ttk.Label(left_box, text="Límite por traba de software (LOCK_ILIMIT):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_ilim_lock = ttk.Combobox(left_box, values=["2.0 A", "3.0 A", "4.0 A", "5.0 A", "6.0 A", "7.0 A", "8.0 A"], state="readonly")
        self.combo_ilim_lock.set("4.0 A")
        self.combo_ilim_lock.pack(fill="x", pady=(2, 10))
        
        # HW_LOCK_ILIMIT (Comparador)
        ttk.Label(left_box, text="Límite por traba de hardware (HW_LOCK_ILIMIT):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_ilim_hw = ttk.Combobox(left_box, values=["3.0 A", "4.0 A", "5.0 A", "6.0 A", "7.0 A", "8.0 A"], state="readonly")
        self.combo_ilim_hw.set("6.0 A")
        self.combo_ilim_hw.pack(fill="x", pady=(2, 15))
        
        # Lado Derecho: Tensiones, Temperatura y EEPROM definitivos
        right_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        right_box.pack(side="right", fill="both", expand=True, padx=(5, 0))
        
        ttk.Label(right_box, text="SITUACIONES DE TENSIONES Y MEMORIA EEPROM", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        # Protección OVP nivel
        ttk.Label(right_box, text="Límite sobretensión de entrada VM (OVP):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_ovp_lvl = ttk.Combobox(right_box, values=["20 V", "32 V"], state="readonly")
        self.combo_ovp_lvl.set("32 V")
        self.combo_ovp_lvl.pack(fill="x", pady=(2, 10))
        
        # Reintentos automáticos (AUTO_RETRY_TIMES)
        ttk.Label(right_box, text="Reintentos tras fallo bloqueante:", style="Card.TLabel").pack(anchor="w", pady=2)
        self.combo_retries = ttk.Combobox(right_box, values=["No Limit", "2", "3", "5", "10", "15", "20"], state="readonly")
        self.combo_retries.set("3")
        self.combo_retries.pack(fill="x", pady=(2, 20))
        
        # Botón de grabado en EEPROM definitivo
        btn_save_eeprom = ttk.Button(right_box, text="GRABAR AJUSTES DE FORMA DEFINITIVA EN EEPROM", style="Accent.TButton", command=self.save_config_to_eeprom_physical)
        btn_save_eeprom.pack(fill="x", pady=10)
        
        # Botón para aplicar límites de corrientes en caliente
        btn_apply_protections = ttk.Button(right_box, text="APLICAR PARÁMETROS DE SEGURIDAD", command=self.apply_protection_cfg)
        btn_apply_protections.pack(fill="x", pady=5)

    # PESTAÑA 6: CONSOLA DE REGISTROS DE BAJO NIVEL
    def build_tab_register_console(self):
        panel = ttk.Frame(self.tab_register_console, padding=10)
        panel.pack(fill="both", expand=True)
        
        # División: Mitad Izquierda (Read/Write directo), Mitad Derecha (Registros Dump completo)
        left_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        left_box.pack(side="left", fill="both", expand=True, padx=(0, 5))
        
        ttk.Label(left_box, text="ACCESO DIRECTO A REGISTROS (I2C)", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        ttk.Label(left_box, text="Dirección en HEX (ej: 8E):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_reg_addr = ttk.Entry(left_box, font=("Consolas", 12))
        self.entry_reg_addr.insert(0, "8e")
        self.entry_reg_addr.pack(fill="x", pady=2)
        
        ttk.Label(left_box, text="Dato de 32 bits en HEX (ej: 00001770):", style="Card.TLabel").pack(anchor="w", pady=2)
        self.entry_reg_val = ttk.Entry(left_box, font=("Consolas", 12))
        self.entry_reg_val.insert(0, "00001770")
        self.entry_reg_val.pack(fill="x", pady=(2, 15))
        
        btn_read_reg = ttk.Button(left_box, text="LEER REGISTRO", command=self.manual_read_reg)
        btn_read_reg.pack(fill="x", pady=5)
        
        btn_write_reg = ttk.Button(left_box, text="ESCRIBIR REGISTRO", command=self.manual_write_reg)
        btn_write_reg.pack(fill="x", pady=5)
        
        # Historial de comandos en consola local
        ttk.Label(left_box, text="Historial de comandos:", style="Card.TLabel").pack(anchor="w", pady=(10, 2))
        self.txt_console = tk.Text(left_box, height=12, bg="#fafbfc", fg="#15803d", font=("Consolas", 9), insertbackground="#1f2937")
        self.txt_console.pack(fill="both", expand=True)
        
        # Lado Derecho: Volcado de registros y Configuración
        right_box = ttk.Frame(panel, style="Card.TFrame", padding=15)
        right_box.pack(side="right", fill="both", expand=True, padx=(5, 0))
        
        ttk.Label(right_box, text="VOLCADO COMPLETO DE SHADOW RAM", style="Subheader.TLabel").pack(anchor="w", pady=(0,15))
        
        btn_dump_eeprom = ttk.Button(right_box, text="EFECTUAR VOLCADO COMPLETO (DUMP)", command=self.dump_all_eeprom_registers)
        right_box.grid_rowconfigure(9, weight=1)
        btn_dump_eeprom.pack(fill="x", pady=5)
        
        self.txt_dump = tk.Text(right_box, bg="#f8fafc", fg="#1f2937", font=("Consolas", 9), wrap="none")
        self.txt_dump.pack(fill="both", expand=True, pady=(10, 0))

    # =========================================================================
    # LÓGICA DE DETECCIÓN Y CONEXIÓN SERIAL (WATCHDOG)
    # =========================================================================
    def scan_serial_ports(self):
        ports = serial.tools.list_ports.comports()
        ports_list = [port.device for port in ports]
        self.combo_ports["values"] = ports_list
        if ports_list:
            self.combo_ports.current(0)

    def toggle_connection(self):
        if not self.serial_connected:
            port = self.combo_ports.get()
            if not port:
                messagebox.showerror("Error", "Por favor selecciona un puerto serial válido.")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=1.0)
                time.sleep(2.0)  # Retardo de autoreset de Arduino Nano
                self.serial_connected = True
                self.btn_connect.configure(text="DESCONECTAR")
                self.lbl_status.configure(text=f"BRIDGE: ONLINE ({port})", foreground="#16a34a")
                self.log_console("-> Conectado exitosamente con Arduino Nano Bridge.")
                
                # Inicializar el driver MCF8316A a través del Bridge
                self.send_command_raw("i")
                
            except Exception as e:
                messagebox.showerror("Error de Conexión", f"No se pudo abrir el puerto serial:\n{str(e)}")
        else:
            self.disconnect_serial()

    def disconnect_serial(self):
        self.serial_connected = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except:
                pass
        self.btn_connect.configure(text="CONECTAR")
        self.lbl_status.configure(text="BRIDGE: OFFLINE", foreground="#dc2626")
        self.log_console("-> Puerto serial desconectado.")

    def send_command_raw(self, cmd_str):
        if not self.serial_connected or not self.ser:
            return None
        with self.serial_lock:
            try:
                self.ser.flushInput()
                self.ser.write(f"{cmd_str}\n".encode("utf-8"))
                # Esperar respuesta terminada en salto de línea
                response = self.ser.readline().decode("utf-8").strip()
                return response
            except Exception as e:
                self.log_console(f"[!] Error de comunicación serial: {str(e)}")
                self.disconnect_serial()
                return None

    # =========================================================================
    # ACCIONES RÁPIDAS DE HARDWARE
    # =========================================================================
    def toggle_motor_power(self):
        if not self.serial_connected:
            messagebox.showwarning("Advertencia", "Conecta primero el Arduino Nano Bridge.")
            return
        if self.g_duty == 0.0:
            self.g_duty = 0.15 # Iniciar con un duty cycle seguro de 15%
            self.slider_duty.set(15)
            self.lbl_slider_val.configure(text="15.0%")
            self.send_command_raw("d 15.0")
            self.send_command_raw("s")
            self.btn_power.configure(text="PARAR MOTOR")
            self.log_console("-> Motor arrancado. PWM Timer1 al 15%.")
        else:
            self.g_duty = 0.0
            self.slider_duty.set(0)
            self.lbl_slider_val.configure(text="0.0%")
            self.send_command_raw("x")
            self.btn_power.configure(text="ARRANCAR MOTOR")
            self.log_console("-> Motor detenido (PWM 0%).")

    def toggle_direction(self):
        if not self.serial_connected:
            return
        self.g_dir = 1 - self.g_dir
        self.send_command_raw(f"f {self.g_dir}")
        self.btn_dir_toggle.configure(text=f"GIRO: {'CW' if self.g_dir == 1 else 'CCW'}")
        self.log_console(f"-> Dirección cambiada a: {'Horario (CW)' if self.g_dir == 1 else 'Antihorario (CCW)'}.")

    def toggle_brake(self):
        if not self.serial_connected:
            return
        self.g_brake = not self.g_brake
        self.send_command_raw(f"b {'1' if self.g_brake else '0'}")
        self.btn_brake_toggle.configure(text=f"FRENO: {'ON' if self.g_brake else 'OFF'}")
        self.log_console(f"-> Freno de hardware {'Activado' if self.g_brake else 'Liberado'}.")

    def toggle_drvoff(self):
        if not self.serial_connected:
            return
        self.g_drvoff = not self.g_drvoff
        self.send_command_raw(f"o {'1' if self.g_drvoff else '0'}")
        self.btn_drvoff_toggle.configure(text=f"H-BRIDGE: {'Hi-Z' if self.g_drvoff else 'EN'}")
        self.log_console(f"-> Compuertas de transistores {'Bloqueadas (Hi-Z)' if self.g_drvoff else 'Habilitadas (Listo)'}.")

    def on_slider_duty_changed(self, val):
        pct = float(val)
        self.lbl_slider_val.configure(text=f"{pct:.1f}%")
        self.g_duty = pct / 100.0
        if self.serial_connected:
            self.send_command_raw(f"d {pct:.1f}")

    # =========================================================================
    # MATEMÁTICAS VECTORIAL PI Y COEFICIENTES (Datasheet Texas Instruments)
    # =========================================================================
    def on_res_scale_changed(self, val):
        code = int(float(val))
        # R [Ohm] ~ codigo * (0.210 / 0x4D)
        r_ohm = code * (0.210 / 0x4D)
        self.lbl_res_val.configure(text=f"Código: 0x{code:02X} (~ {r_ohm:.4f} Ohm f-n)")

    def on_ind_scale_changed(self, val):
        code = int(float(val))
        # L [mH] ~ codigo * (0.013 / 0x08)
        l_mh = code * (0.013 / 0x08)
        self.lbl_ind_val.configure(text=f"Código: 0x{code:02X} (~ {l_mh:.4f} mH f-n)")

    def on_bemf_scale_changed(self, val):
        code = int(float(val))
        # Ke [mV/Hz] ~ codigo * (5.6 / 0x21)
        ke_mvhz = code * (5.6 / 0x21)
        self.lbl_bemf_val.configure(text=f"Código: 0x{code:02X} (~ {ke_mvhz:.2f} mV/Hz)")

    def decode_pi_to_float(self, code, factor):
        exp = (code >> 8) & 0x03
        mant = code & 0xFF
        val = float(mant)
        if exp == 1: val /= 10.0
        elif exp == 2: val /= 100.0
        elif exp == 3: val /= 1000.0
        return val * factor

    def encode_pi_coeff(self, target_val, factor):
        if target_val <= 0.0:
            return 0
        normalized = target_val / factor
        best_exp = 0
        best_mant = 0
        min_err = 999999.0
        for exp in range(4):
            power = 1.0
            if exp == 1: power = 10.0
            elif exp == 2: power = 100.0
            elif exp == 3: power = 1000.0
            
            mant_f = normalized * power
            mant = int(round(mant_f))
            if 0 <= mant <= 255:
                actual = float(mant) / power
                err = abs(actual - normalized)
                if err < min_err:
                    min_err = err
                    best_exp = exp
                    best_mant = mant
        return (best_exp << 8) | best_mant

    def apply_manual_motor_params(self):
        if not self.serial_connected:
            return
        res_code = int(self.scale_res.get())
        ind_code = int(self.scale_ind.get())
        bemf_code = int(self.scale_bemf.get())
        
        # 1. Leer y modificar CLOSED_LOOP2 (0x8A)
        # MOTOR_RES bits[15:8], MOTOR_IND bits[7:0]
        res_8a = self.send_command_raw(f"g {self.REG_CLOSED_LOOP2:X}")
        if res_8a and ":" in res_8a:
            raw_val = int(res_8a.split(":")[1], 16)
            raw_val &= 0xFFFF0000
            raw_val |= (res_code << 8) | ind_code
            self.send_command_raw(f"w {self.REG_CLOSED_LOOP2:X} {raw_val:08X}")
            
        # 2. Leer y modificar CLOSED_LOOP3 (0x8C)
        # MOTOR_BEMF_CONST bits[30:23]
        res_8c = self.send_command_raw(f"g {self.REG_CLOSED_LOOP3:X}")
        if res_8c and ":" in res_8c:
            raw_val = int(res_8c.split(":")[1], 16)
            raw_val &= 0xC03FFFFF
            raw_val |= (bemf_code << 23)
            self.send_command_raw(f"w {self.REG_CLOSED_LOOP3:X} {raw_val:08X}")
            
        self.log_console("-> Parámetros manuales de motor aplicados shadow.")
        messagebox.showinfo("Éxito", "Parámetros R, L y Ke cargados en shadow RAM.")

    def apply_pi_gains(self):
        if not self.serial_connected:
            return
        try:
            skp = float(self.entry_spd_kp.get())
            ski = float(self.entry_spd_ki.get())
            ckp = float(self.entry_cur_kp.get())
            cki = float(self.entry_cur_ki.get())
        except ValueError:
            messagebox.showerror("Error", "Ingresa valores numéricos válidos en las ganancias PI.")
            return
            
        code_skp = self.encode_pi_coeff(skp, 0.01)
        code_ski = self.encode_pi_coeff(ski, 0.1)
        code_ckp = self.encode_pi_coeff(ckp, 1.0)
        code_cki = self.encode_pi_coeff(cki, 1.0)
        
        # Escribir Kp velocidad (3 bits MSB en 0x8C [2:0], 7 bits LSB en 0x8E [30:24])
        res_8c = self.send_command_raw(f"g {self.REG_CLOSED_LOOP3:X}")
        if res_8c and ":" in res_8c:
            raw_val = int(res_8c.split(":")[1], 16)
            raw_val &= 0xFFFFFFF8
            raw_val |= ((code_skp >> 7) & 0x07)
            # Escribir también Kp/Ki de corriente en 0x8C
            # bits 22-13: CURR_LOOP_KP, bits 12-3: CURR_LOOP_KI
            raw_val &= 0xFFC00007
            raw_val |= (code_ckp << 13) | (code_cki << 3)
            self.send_command_raw(f"w {self.REG_CLOSED_LOOP3:X} {raw_val:08X}")
            
        res_8e = self.send_command_raw(f"g {self.REG_CLOSED_LOOP4:X}")
        if res_8e and ":" in res_8e:
            raw_val = int(res_8e.split(":")[1], 16)
            raw_val &= 0x00003FFF # Limpiar bits 30-14
            raw_val |= (uint32_t(code_skp & 0x7F) << 24) | (uint32_t(code_ski) << 14)
            self.send_command_raw(f"w {self.REG_CLOSED_LOOP4:X} {raw_val:08X}")
            
        self.log_console("-> Parámetros de lazos PI de control actualizados.")
        messagebox.showinfo("Éxito", "Parámetros de controladores PI aplicados shadow.")

    # =========================================================================
    # CARGAR RAMPAS Y CONFIGURACIÓN DE ARRANQUE
    # =========================================================================
    def apply_startup_ramps_cfg(self):
        if not self.serial_connected:
            return
        # Obtener valores seleccionados
        startup_idx = ["Align", "Double Align", "IPD (Detección de posición)", "Slow First Cycle"].index(self.combo_startup.get())
        max_rpm = int(self.entry_max_rpm.get())
        a1_val = self.combo_a1.get()
        a2_val = self.combo_a2.get()
        cl_acc_val = self.combo_cl_acc.get()
        cl_slow_val = self.combo_cl_slow.get()
        handoff_val = self.combo_handoff.get().replace("%", "")
        
        # Traspasar a códigos de registro
        a1_list = ["0.01", "0.05", "1", "2.5", "5", "10", "25", "50", "75", "100", "250", "500", "750", "1000", "5000", "10000"]
        a1_code = a1_list.index(a1_val) if a1_val in a1_list else 7
        
        a2_list = ["0.0", "0.05", "1", "2.5", "5", "10", "25", "50", "75", "100", "250", "500", "750", "1000", "5000", "10000"]
        a2_code = a2_list.index(a2_val) if a2_val in a2_list else 4
        
        # Conversión de RPM a Hz eléctricos: Hz = (RPM / 60) * pares_de_polos
        max_hz = (max_rpm / 60.0) * 7.0
        max_speed_val = int(max_hz * 6)
        if max_speed_val > 0x3FFF: max_speed_val = 0x3FFF
        
        # Escribir MAX_SPEED en CLOSED_LOOP4 (0x8E) bits 13-0
        res_8e = self.send_command_raw(f"g {self.REG_CLOSED_LOOP4:X}")
        if res_8e and ":" in res_8e:
            raw_val = int(res_8e.split(":")[1], 16)
            raw_val &= 0xFFFFC000
            raw_val |= max_speed_val
            self.send_command_raw(f"w {self.REG_CLOSED_LOOP4:X} {raw_val:08X}")
            
        # Escribir MOTOR_STARTUP1 (0x84) bits 30-29 para método de arranque
        res_84 = self.send_command_raw(f"g {self.REG_MOTOR_STARTUP1:X}")
        if res_84 and ":" in res_84:
            raw_val = int(res_84.split(":")[1], 16)
            raw_val &= 0x9FFFFFFF
            raw_val |= (startup_idx << 29)
            self.send_command_raw(f"w {self.REG_MOTOR_STARTUP1:X} {raw_val:08X}")
            
        # Escribir MOTOR_STARTUP2 (0x86)
        res_86 = self.send_command_raw(f"g {self.REG_MOTOR_STARTUP2:X}")
        if res_86 and ":" in res_86:
            raw_val = int(res_86.split(":")[1], 16)
            # Limpiar A1 (26-23), A2 (22-19), AUTO_HANDOFF_EN (18), OPN_CL_HANDOFF_THR (17-13)
            raw_val &= 0xF0031FFF
            
            # Handoff map
            handoff_pct = float(handoff_val)
            handoff_code = int(handoff_pct) # Aproximación rápida
            if handoff_code > 31: handoff_code = 31
            
            raw_val |= (a1_code << 23) | (a2_code << 19) | (int(self.var_autohandoff.get()) << 18) | (handoff_code << 13)
            self.send_command_raw(f"w {self.REG_MOTOR_STARTUP2:X} {raw_val:08X}")
            
        # Escribir CLOSED_LOOP1 (0x88) para CL_ACC (29-25)
        cl_acc_code = self.acc_table.index(float(cl_acc_val)) if cl_acc_val != "No limit" else 31
        res_88 = self.send_command_raw(f"g {self.REG_CLOSED_LOOP1:X}")
        if res_88 and ":" in res_88:
            raw_val = int(res_88.split(":")[1], 16)
            raw_val &= 0xC1FFFFFF
            raw_val |= (cl_acc_code << 25)
            self.send_command_raw(f"w {self.REG_CLOSED_LOOP1:X} {raw_val:08X}")
            
        # Escribir INT_ALGO_2 (0xA2) para CL_SLOW_ACC (9-6)
        slow_acc_list = ["0.1", "1", "2", "3", "5", "10", "20", "30", "40", "50", "100", "200", "500", "750", "1000", "2000"]
        cl_slow_code = slow_acc_list.index(cl_slow_val) if cl_slow_val in slow_acc_list else 10
        res_a2 = self.send_command_raw(f"g {self.REG_INT_ALGO_2:X}")
        if res_a2 and ":" in res_a2:
            raw_val = int(res_a2.split(":")[1], 16)
            raw_val &= 0xFFFFFC3F
            raw_val |= (cl_slow_code << 6)
            self.send_command_raw(f"w {self.REG_INT_ALGO_2:X} {raw_val:08X}")
            
        self.log_console("-> Parámetros de arranque, rampas de lazo abierto y cerrado actualizados.")
        messagebox.showinfo("Éxito", "Parámetros de rampa y arranque sintonizados.")

    # =========================================================================
    # EJECUTAR CALIBRACIÓN MPET INTERACTIVA DESDE PYTHON (ESTADO A ESTADO)
    # =========================================================================
    def run_mpet_calibration_wizard(self):
        if not self.serial_connected:
            messagebox.showwarning("Conexión requerida", "Conecta primero el Arduino Nano Bridge.")
            return
        if self.mpet_running:
            return
            
        self.mpet_running = True
        self.btn_run_mpet.configure(state="disabled", text="CALIBRANDO...")
        self.progress_mpet["value"] = 5
        self.lbl_mpet_state.configure(text="PREPARANDO DRIVER (LIMPIANDO FALLAS)...", foreground="#16a34a")
        
        # Lanzar hilo asíncrono para no bloquear la GUI durante la medición de 10-15s
        threading.Thread(target=self.mpet_calibration_thread_proc).start()

    def mpet_calibration_thread_proc(self):
        # 1. Detener PWM y liberar freno
        self.send_command_raw("x")
        self.send_command_raw("b 0")
        self.send_command_raw("o 0") # Asegura compuertas habilitadas
        time.sleep(0.3)
        self.send_command_raw("c") # Limpiar fallas
        time.sleep(0.1)
        
        # 2. Desensibilizar parada (STAT_DETECT_THR = 7h / 1500mV) en ISD_CONFIG (0x80)
        res_80 = self.send_command_raw(f"g {self.REG_ISD_CONFIG:X}")
        if res_80 and ":" in res_80:
            val = int(res_80.split(":")[1], 16)
            val &= 0x000001C0
            val |= (0x07 << 6) # Subir umbral a 1500mV
            self.send_command_raw(f"w {self.REG_ISD_CONFIG:X} {val:08X}")
            time.sleep(0.05)
            
        # 3. Configurar rampa suave y corriente MPET Ke en INT_ALGO_1 (0xA0)
        curr_ref_str = self.combo_mpet_curr.get().split(" ")[0]
        slew_rate_str = self.combo_mpet_slew.get().split(" ")[0]
        
        curr_ref_idx = ["1", "2", "3", "4", "5", "6", "7", "8"].index(curr_ref_str)
        slew_rate_idx = ["0.5", "1", "2", "3", "5", "10"].index(slew_rate_str) + 1 # Desplazado
        
        res_a0 = self.send_command_raw(f"g {self.REG_INT_ALGO_1:X}")
        if res_a0 and ":" in res_a0:
            val = int(res_a0.split(":")[1], 16)
            val &= 0xFFFFF800 # Limpiar bits de medición MPET
            val |= (curr_ref_idx << 8) | (slew_rate_idx << 3)
            self.send_command_raw(f"w {self.REG_INT_ALGO_1:X} {val:08X}")
            time.sleep(0.05)
            
        # Habilitar selección de parámetros personalizados MPET en INT_ALGO_2 (0xA2)
        res_a2 = self.send_command_raw(f"g {self.REG_INT_ALGO_2:X}")
        if res_a2 and ":" in res_a2:
            val = int(res_a2.split(":")[1], 16)
            val |= 0x00000002 # MPET_KE_MEAS_PARAMETER_SELECT = 1
            self.send_command_raw(f"w {self.REG_INT_ALGO_2:X} {val:08X}")
            time.sleep(0.05)
            
        # 4. Construir comando ALGO_CTRL2 (0xEE)
        # Bits: CMD (5), R (4), L (3), KE (2), MECH (1), WRITE_SHADOW (0)
        cmd_val = 0
        if self.var_mpet_r.get(): cmd_val |= (1 << 4)
        if self.var_mpet_l.get(): cmd_val |= (1 << 3)
        if self.var_mpet_ke.get(): cmd_val |= (1 << 2)
        if self.var_mpet_shadow.get(): cmd_val |= (1 << 0)
        cmd_val |= (1 << 5) # MPET_CMD = 1
        
        self.send_command_raw(f"w {self.REG_ALGO_CTRL2:X} {cmd_val:08X}")
        time.sleep(0.1)
        
        # Iniciar duty cycle al 15% para aceleración de lazo abierto
        self.send_command_raw("d 15.0")
        time.sleep(0.2)
        
        # 5. Bucle de monitoreo leyendo ALGORITHM_STATE (0x210)
        start_time = time.time()
        timeout = 25.0
        success = False
        
        while (time.time() - start_time) < timeout:
            res_state = self.send_command_raw(f"g {self.REG_ALGORITHM_STATE:X}")
            if res_state and ":" in res_state:
                raw_val = int(res_state.split(":")[1], 16)
                state = raw_val & 0xFFFF
                
                # Actualizar barra y textos según estado del algoritmo
                if state == 0x11:
                    self.progress_mpet["value"] = 20
                    self.lbl_mpet_state.configure(text="ESTADO: FRENANDO MOTOR (ASEGURANDO PARADA)...")
                elif state == 0x13:
                    self.progress_mpet["value"] = 50
                    self.lbl_mpet_state.configure(text="ESTADO: MIDIENDO RESISTENCIA E INDUCTANCIA Bobinas...")
                elif state == 0x14:
                    self.progress_mpet["value"] = 80
                    self.lbl_mpet_state.configure(text="ESTADO: ACELERANDO EN LAZO ABIERTO (MEDICIÓN KE)...")
                elif state == 0x17:
                    self.progress_mpet["value"] = 100
                    self.lbl_mpet_state.configure(text="ESTADO: ¡CALIBRACIÓN COMPLETADA CON ÉXITO!", foreground="#16a34a")
                    success = True
                    break
                elif state == 0x18:
                    self.lbl_mpet_state.configure(text="ESTADO: ¡FALLÓ MEDICIÓN MPET (PÉRDIDA PASO)!", foreground="#dc2626")
                    break
                
            time.sleep(0.4)
            
        # Apagar PWM tras finalizar
        self.send_command_raw("x")
        
        if success:
            # Leer e importar los resultados del chip
            res_params = self.send_command_raw(f"g {self.REG_MTR_PARAMS:X}")
            if res_params and ":" in res_params:
                raw_val = int(res_params.split(":")[1], 16)
                r_measured = (raw_val >> 24) & 0xFF
                ke_measured = (raw_val >> 16) & 0xFF
                l_measured = (raw_val >> 8) & 0xFF
                
                # Actualizar sliders visuales de la pestaña FOC
                self.scale_res.set(r_measured)
                self.scale_ind.set(l_measured)
                self.scale_bemf.set(ke_measured)
                
                # Disparar actualización manual de etiquetas
                self.on_res_scale_changed(r_measured)
                self.on_ind_scale_changed(l_measured)
                self.on_bemf_scale_changed(ke_measured)
                
                self.log_console(f"-> MPET Completado: R=0x{r_measured:02X}, L=0x{l_measured:02X}, Ke=0x{ke_measured:02X}")
                messagebox.showinfo("MPET Completado", "Mediciones finalizadas con éxito y cargadas en la interfaz.")
        else:
            messagebox.showerror("Error MPET", "La calibración automática expiró o se desincronizó.")
            
        self.mpet_running = False
        self.btn_run_mpet.configure(state="normal", text="DANZAR LA AUTOCALIBRACIÓN (MPET)")

    # =========================================================================
    # CONFIGURAR LÍMITES DE CORRIENTE Y SEGURIDADES
    # =========================================================================
    def apply_protection_cfg(self):
        if not self.serial_connected:
            return
            
        ilim_cl_val = self.combo_ilim_cl.get().split(" ")[0]
        ilim_ol_val = self.combo_ilim_ol.get().split(" ")[0]
        ilim_lock_val = self.combo_ilim_lock.get().split(" ")[0]
        ilim_hw_val = self.combo_ilim_hw.get().split(" ")[0]
        ovp_lvl_val = self.combo_ovp_lvl.get().split(" ")[0]
        retries_val = self.combo_retries.get()
        
        # Mapear amperios a códigos de 4 bits
        code_cl = self.current_table.index(float(ilim_cl_val))
        code_ol = self.current_table.index(float(ilim_ol_val))
        code_lock = self.current_table.index(float(ilim_lock_val))
        code_hw = self.current_table.index(float(ilim_hw_val))
        
        # Escribir ILIMIT en FAULT_CONFIG1 (0x90)
        # ILIMIT (30-27), HW_LOCK_ILIMIT (26-23), LOCK_ILIMIT (22-19)
        res_90 = self.send_command_raw(f"g {self.REG_FAULT_CONFIG1:X}")
        if res_90 and ":" in res_90:
            val = int(res_90.split(":")[1], 16)
            val &= 0x0007FFFF # Limpiar bits de corrientes
            val |= (code_cl << 27) | (code_hw << 23) | (code_lock << 19)
            self.send_command_raw(f"w {self.REG_FAULT_CONFIG1:X} {val:08X}")
            time.sleep(0.05)
            
        # Escribir OVP en GD_CONFIG1 (0xAC)
        # OVP_SEL: bit 19 (0 = 32V, 1 = 20V), OVP_EN: bit 18
        code_ovp = 0 if ovp_lvl_val == "32" else 1
        res_ac = self.send_command_raw(f"g {self.REG_GD_CONFIG1:X}")
        if res_ac and ":" in res_ac:
            val = int(res_ac.split(":")[1], 16)
            val &= ~(3 << 18) # Limpiar 19 y 18
            val |= (code_ovp << 19) | (1 << 18) # Forzar habilitado
            self.send_command_raw(f"w {self.REG_GD_CONFIG1:X} {val:08X}")
            time.sleep(0.05)
            
        # Escribir Reintentos en FAULT_CONFIG2 (0x92) bits 2-0
        retry_idx = ["No Limit", "2", "3", "5", "10", "15", "20"].index(retries_val)
        res_92 = self.send_command_raw(f"g {self.REG_FAULT_CONFIG2:X}")
        if res_92 and ":" in res_92:
            val = int(res_92.split(":")[1], 16)
            val &= ~0x00000007
            val |= retry_idx
            self.send_command_raw(f"w {self.REG_FAULT_CONFIG2:X} {val:08X}")
            
        self.log_console("-> Parámetros de seguridad de corrientes y VM actualizados.")
        messagebox.showinfo("Éxito", "Límites de seguridad inyectados shadow.")

    def save_config_to_eeprom_physical(self):
        if not self.serial_connected:
            return
        if messagebox.askyesno("Confirmación EEPROM", "¿Estás seguro de grabar la configuración activa de shadow RAM en la memoria EEPROM física?\nEsto guardará de forma no volátil la sintonización."):
            # Escribir clave de TI en DEV_CTRL (0xEA)
            # Clave: 0x8A500000
            res = self.send_command_raw(f"w {0xEA:X} 8A500000")
            if res and "OK" in res:
                self.log_console("-> Comando de grabación enviado. Esperando 100ms...")
                time.sleep(0.12)
                self.log_console("-> ¡Configuración grabada con éxito de forma definitiva en la EEPROM física!")
                messagebox.showinfo("Grabado Exitoso", "¡Parámetros del motor grabados permanentemente en EEPROM!")
            else:
                messagebox.showerror("Error", "No se pudo realizar el grabado en la memoria EEPROM.")

    # =========================================================================
    # ACCESO DIRECTO MANUAL A REGISTROS
    # =========================================================================
    def manual_read_reg(self):
        if not self.serial_connected:
            return
        addr_str = self.entry_reg_addr.get().strip()
        try:
            addr = int(addr_str, 16)
        except ValueError:
            messagebox.showerror("Error", "Dirección hexadecimal incorrecta.")
            return
        res = self.send_command_raw(f"g {addr:X}")
        if res and ":" in res:
            val_str = res.split(":")[1]
            self.entry_reg_val.delete(0, tk.END)
            self.entry_reg_val.insert(0, val_str)
            self.log_console(f"I2C Read [0x{addr:02X}] = 0x{val_str}")
        else:
            self.log_console(f"[FAIL] Read [0x{addr:02X}]")

    def manual_write_reg(self):
        if not self.serial_connected:
            return
        addr_str = self.entry_reg_addr.get().strip()
        val_str = self.entry_reg_val.get().strip()
        try:
            addr = int(addr_str, 16)
            val = int(val_str, 16)
        except ValueError:
            messagebox.showerror("Error", "Dirección o valor hexadecimales incorrectos.")
            return
        res = self.send_command_raw(f"w {addr:X} {val:08X}")
        if res and "OK" in res:
            self.log_console(f"I2C Write [0x{addr:02X}] = 0x{val:08X} [OK]")
        else:
            self.log_console(f"[FAIL] Write [0x{addr:02X}]")

    def dump_all_eeprom_registers(self):
        if not self.serial_connected:
            return
        self.txt_dump.delete("1.0", tk.END)
        self.txt_dump.insert(tk.END, "=== VOLCADO DE CONFIGURACIÓN SHADOW DEL CHIP ===\n\n")
        
        regs = [
            (0x80, "ISD_CONFIG"),
            (0x82, "REV_DRIVE_CONFIG"),
            (0x84, "MOTOR_STARTUP1"),
            (0x86, "MOTOR_STARTUP2"),
            (0x88, "CLOSED_LOOP1"),
            (0x8A, "CLOSED_LOOP2"),
            (0x8C, "CLOSED_LOOP3"),
            (0x8E, "CLOSED_LOOP4"),
            (0x90, "FAULT_CONFIG1"),
            (0x92, "FAULT_CONFIG2"),
            (0xA0, "INT_ALGO_1"),
            (0xA2, "INT_ALGO_2"),
            (0xA4, "PIN_CONFIG"),
            (0xA6, "DEVICE_CONFIG1"),
            (0xA8, "DEVICE_CONFIG2"),
            (0xAA, "PERI_CONFIG1"),
            (0xAC, "GD_CONFIG1"),
            (0xAE, "GD_CONFIG2")
        ]
        
        for addr, name in regs:
            res = self.send_command_raw(f"g {addr:X}")
            if res and ":" in res:
                val = res.split(":")[1]
                self.txt_dump.insert(tk.END, f"  0x{addr:02X} ({name:<16}) = 0x{val}\n")
            else:
                self.txt_dump.insert(tk.END, f"  0x{addr:02X} ({name:<16}) = [I2C NACK / FAIL]\n")
            time.sleep(0.01)

    # =========================================================================
    # LAZO ASÍNCRONO DE TELEMETRÍA Y CONTROL DE OSCILOSCOPIO (10 HZ)
    # =========================================================================
    def toggle_scope_stream(self):
        self.tele_streaming = not self.tele_streaming
        self.btn_stream.configure(text="REANUDAR OSCILOSCOPIO" if not self.tele_streaming else "PAUSAR OSCILOSCOPIO")

    def update_telemetry_loop(self):
        if self.serial_connected and self.tele_streaming and not self.mpet_running:
            # Leer telemetría de alta velocidad mediante el comando 't'
            res = self.send_command_raw("t")
            if res and res.startswith("T "):
                try:
                    payload = res[2:].split(",")
                    raw_vm = int(payload[0], 16)
                    raw_cur = int(payload[1], 16)
                    raw_spd = int(payload[2], 16)
                    raw_state = int(payload[3], 16)
                    
                    # Decodificar formatos de coma fija de Texas Instruments (IQ27)
                    vm = (raw_vm * 60.0) / 134217728.0
                    
                    signed_cur = raw_cur if raw_cur < 0x80000000 else raw_cur - 0x100000000
                    current_amps = (signed_cur * 1.25) / 134217728.0
                    
                    # Frecuencia eléctrica actual
                    signed_spd = raw_spd if raw_spd < 0x80000000 else raw_spd - 0x100000000
                    speed_hz = (signed_spd / 134217728.0) * 1000.0  # Asumiendo Max 1000 Hz eléctricos
                    rpm = (speed_hz * 60.0) / 7.0
                    if rpm < 0: rpm = 0
                    
                    state_code = raw_state & 0xFFFF
                    
                    # Traducir nombre del estado lógico
                    states_dict = {
                        0x00: "MOTOR_IDLE",
                        0x01: "MOTOR_STANDBY",
                        0x03: "MOTOR_BRAKE_ON_START",
                        0x06: "MOTOR_ALIGN",
                        0x07: "MOTOR_OPEN_LOOP",
                        0x08: "MOTOR_CLOSED_LOOP_UNALIGNED",
                        0x09: "MOTOR_CLOSED_LOOP_ALIGNED",
                        0x0E: "MOTOR_FAULT",
                        0x13: "MPET_RL_MEASURE",
                        0x14: "MPET_KE_MEASURE",
                        0x17: "MPET_DONE",
                    }
                    state_name = states_dict.get(state_code, f"STATE_0x{state_code:02X}")
                    
                    # Actualizar textos e indicadores en la pestaña 1
                    self.lbl_tele_rpm.configure(text=f"{int(rpm)}")
                    self.lbl_tele_vm.configure(text=f"{vm:.2f} V")
                    self.lbl_tele_ibus.configure(text=f"{int(current_amps * 1000.0)} mA")
                    self.lbl_tele_state.configure(text=state_name, foreground="#16a34a" if state_code == 0x09 else self.accent_color)
                    
                    # Actualizar historial y re-dibujar el osciloscopio
                    self.rpm_history.pop(0)
                    self.rpm_history.append(rpm)
                    self.v_history.pop(0)
                    self.v_history.append(vm)
                    self.i_history.pop(0)
                    self.i_history.append(current_amps * 1000.0)
                    
                    self.draw_scope()
                    
                except Exception as e:
                    pass
                    
        self.after(100, self.update_telemetry_loop) # Ejecutar cada 100ms (10 Hz)

    def draw_scope(self):
        w = self.scope_canvas.winfo_width()
        h = self.scope_canvas.winfo_height()
        if w < 10 or h < 10:
            return
            
        self.scope_canvas.delete("all")
        
        # Dibujar rejilla de osciloscopio
        for y in range(0, h, 40):
            self.scope_canvas.create_line(0, y, w, y, fill="#d7dce3", dash=(2, 4))
        for x in range(0, w, 40):
            self.scope_canvas.create_line(x, 0, x, h, fill="#d7dce3", dash=(2, 4))
            
        # Graficar RPM (Línea Verde)
        max_rpm_scale = 4000.0
        points_rpm = []
        for idx, val in enumerate(self.rpm_history):
            x_coord = (idx / float(self.history_len)) * w
            y_coord = h - ((val / max_rpm_scale) * (h - 20)) - 10
            points_rpm.append((x_coord, y_coord))
        if len(points_rpm) > 1:
            self.scope_canvas.create_line(points_rpm, fill="#16a34a", width=2)
            
        # Graficar corriente en mA (Línea Azul)
        max_i_scale = 4000.0
        points_i = []
        for idx, val in enumerate(self.i_history):
            x_coord = (idx / float(self.history_len)) * w
            y_coord = h - ((val / max_i_scale) * (h - 20)) - 10
            points_i.append((x_coord, y_coord))
        if len(points_i) > 1:
            self.scope_canvas.create_line(points_i, fill="#2563eb", width=1.5)
            
        # Leyenda flotante
        self.scope_canvas.create_text(20, 20, anchor="w", text=f"Verde: RPM del Eje (Escala 4k)", fill="#16a34a", font=("Consolas", 8, "bold"))
        self.scope_canvas.create_text(20, 35, anchor="w", text=f"Azul: Corriente de Bus (Escala 4A)", fill="#2563eb", font=("Consolas", 8, "bold"))

    # =========================================================================
    # UTILIDADES GENERALES
    # =========================================================================
    def log_console(self, text):
        self.txt_console.insert(tk.END, f"{text}\n")
        self.txt_console.see(tk.END)

if __name__ == "__main__":
    app = MCF8316AConfigurator()
    app.mainloop()
