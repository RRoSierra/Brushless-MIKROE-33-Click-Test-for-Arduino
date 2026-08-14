import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
try:
    import serial
    import serial.tools.list_ports
except ImportError:
    import subprocess
    import sys
    subprocess.check_call([sys.executable, "-m", "pip", "install", "pyserial"])
    import serial
    import serial.tools.list_ports
import time
import threading

class MCF8316AConfigurator(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MCF8316A - Visual FOC Driver Configurator")
        self.geometry("900x700")
        self.minsize(850, 650)
        
        self.serial_conn = None
        self.is_connected = False
        
        # Current register state cache
        self.reg_cache = {
            0x80: 0, 0x82: 0, 0x84: 0, 0x86: 0, 
            0x88: 0, 0x8A: 0, 0x8C: 0, 0x8E: 0, 
            0x90: 0, 0x92: 0, 0x94: 0, 0x96: 0,
            0xAA: 0, 0xAC: 0, 0xAE: 0
        }

        self.create_connection_panel()
        self.create_notebook_tabs()
        self.create_log_console()

    def create_connection_panel(self):
        conn_frame = ttk.LabelFrame(self, text=" Conexión Serial Arduino ", padding=10)
        conn_frame.pack(fill="x", padx=10, pady=10)

        ttk.Label(conn_frame, text="Puerto COM:").pack(side="left", padx=5)
        self.port_combo = ttk.Combobox(conn_frame, width=15, state="readonly")
        self.port_combo.pack(side="left", padx=5)
        self.refresh_ports()

        ttk.Button(conn_frame, text="🔄 Actualizar", command=self.refresh_ports).pack(side="left", padx=2)

        ttk.Label(conn_frame, text="Baudrate:").pack(side="left", padx=(15, 5))
        self.baud_combo = ttk.Combobox(conn_frame, width=10, values=["9600", "57600", "115200"], state="readonly")
        self.baud_combo.set("115200")
        self.baud_combo.pack(side="left", padx=5)

        self.connect_btn = ttk.Button(conn_frame, text="Conectar", command=self.toggle_connection)
        self.connect_btn.pack(side="left", padx=15)

        self.status_lbl = ttk.Label(conn_frame, text="Desconectado", foreground="red", font=("Arial", 10, "bold"))
        self.status_lbl.pack(side="right", padx=10)

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)

    def toggle_connection(self):
        if not self.is_connected:
            port = self.port_combo.get()
            baud = int(self.baud_combo.get())
            if not port:
                messagebox.showerror("Error", "Selecciona un puerto COM válido.")
                return
            try:
                self.serial_conn = serial.Serial(port, baud, timeout=1)
                time.sleep(1.5) # Wait for Arduino reset
                self.is_connected = True
                self.connect_btn.config(text="Desconectar")
                self.status_lbl.config(text="Conectado", foreground="green")
                self.log("Conectado exitosamente a " + port)
                
                # Auto-inicializar el driver desde Python
                self.log("\nEnviando comando de inicialización (i)...")
                init_resp = self.send_serial_cmd("i")
                self.log(init_resp.strip())
                
            except Exception as e:
                messagebox.showerror("Error de Conexión", str(e))
        else:
            try:
                if self.serial_conn and self.serial_conn.is_open:
                    self.serial_conn.close()
                self.is_connected = False
                self.connect_btn.config(text="Conectar")
                self.status_lbl.config(text="Desconectado", foreground="red")
                self.log("Puerto serie desconectado.")
            except Exception as e:
                print(e)

    def create_notebook_tabs(self):
        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill="both", expand=True, padx=10, pady=5)

        self.tab_currents = ttk.Frame(self.notebook, padding=10)
        self.tab_startup = ttk.Frame(self.notebook, padding=10)
        self.tab_closedloop = ttk.Frame(self.notebook, padding=10)
        self.tab_hardware = ttk.Frame(self.notebook, padding=10)

        self.notebook.add(self.tab_currents, text="⚡ Límites de Corriente (8A)")
        self.notebook.add(self.tab_startup, text="🚀 Arranque & Lazo Abierto")
        self.notebook.add(self.tab_closedloop, text="🔄 Lazo Cerrado & FOC")
        self.notebook.add(self.tab_hardware, text="⚙️ Hardware & Bus (OVP/Buck)")

        # Nuevas pestañas de configuración avanzada y control
        self.tab_motor = ttk.Frame(self.notebook, padding=10)
        self.tab_pi = ttk.Frame(self.notebook, padding=10)
        self.tab_run = ttk.Frame(self.notebook, padding=10)

        self.notebook.add(self.tab_motor, text="🧲 Parámetros Motor (R, L, Kv)")
        self.notebook.add(self.tab_pi, text="🎛️ Controladores PI")
        self.notebook.add(self.tab_run, text="🏎️ Control PWM / Velocidad")

        self.build_currents_tab()
        self.build_startup_tab()
        self.build_closedloop_tab()
        self.build_hardware_tab()
        self.build_motor_tab()
        self.build_pi_tab()
        self.build_run_tab()

    def build_currents_tab(self):
        current_options = [
            "0.125 A", "0.25 A", "0.5 A", "1.0 A", "1.5 A", "2.0 A", "2.5 A", "3.0 A",
            "3.5 A", "4.0 A", "4.5 A", "5.0 A", "5.5 A", "6.0 A", "7.0 A", "8.0 A (Max)"
        ]

        lbl = ttk.Label(self.tab_currents, text="Maximiza todas las opciones de corriente hasta los 8A permitidos por el silicio:", font=("Arial", 10, "italic"))
        lbl.grid(row=0, column=0, columnspan=2, sticky="w", pady=5)

        # ILIMIT
        ttk.Label(self.tab_currents, text="Lazo Cerrado (ILIMIT [0x90]):").grid(row=1, column=0, sticky="w", pady=8)
        self.cb_ilimit = ttk.Combobox(self.tab_currents, values=current_options, state="readonly", width=25)
        self.cb_ilimit.grid(row=1, column=1, sticky="w", padx=10)
        self.cb_ilimit.set("8.0 A (Max)")

        # HW_LOCK_ILIMIT
        ttk.Label(self.tab_currents, text="Bloqueo por Hardware (HW_LOCK_ILIMIT [0x90]):").grid(row=2, column=0, sticky="w", pady=8)
        self.cb_hwlock = ttk.Combobox(self.tab_currents, values=current_options, state="readonly", width=25)
        self.cb_hwlock.grid(row=2, column=1, sticky="w", padx=10)
        self.cb_hwlock.set("8.0 A (Max)")

        # LOCK_ILIMIT
        ttk.Label(self.tab_currents, text="Bloqueo por ADC/Software (LOCK_ILIMIT [0x90]):").grid(row=3, column=0, sticky="w", pady=8)
        self.cb_swlock = ttk.Combobox(self.tab_currents, values=current_options, state="readonly", width=25)
        self.cb_swlock.grid(row=3, column=1, sticky="w", padx=10)
        self.cb_swlock.set("8.0 A (Max)")

        # OL_ILIMIT
        ttk.Label(self.tab_currents, text="Lazo Abierto (OL_ILIMIT [0x86]):").grid(row=4, column=0, sticky="w", pady=8)
        self.cb_ollimit = ttk.Combobox(self.tab_currents, values=current_options, state="readonly", width=25)
        self.cb_ollimit.grid(row=4, column=1, sticky="w", padx=10)
        self.cb_ollimit.set("8.0 A (Max)")

        # BUS_CURRENT_LIMIT
        ttk.Label(self.tab_currents, text="Límite de Corriente de Bus (BUS_CURRENT_LIMIT [0xAA]):").grid(row=5, column=0, sticky="w", pady=8)
        self.cb_buslimit = ttk.Combobox(self.tab_currents, values=current_options, state="readonly", width=25)
        self.cb_buslimit.grid(row=5, column=1, sticky="w", padx=10)
        self.cb_buslimit.set("8.0 A (Max)")

        self.chk_bus_en = ttk.Checkbutton(self.tab_currents, text="Habilitar Límite de Bus de Potencia")
        self.chk_bus_en.grid(row=6, column=0, columnspan=2, sticky="w", pady=5)
        self.chk_bus_en.state(['selected'])

    def build_startup_tab(self):
        ttk.Label(self.tab_startup, text="Método de Arranque (MTR_STARTUP [0x84]):").grid(row=0, column=0, sticky="w", pady=8)
        self.cb_startup_method = ttk.Combobox(self.tab_startup, values=["Align (Alineación)", "Double Align", "IPD (Inicial)", "Slow First Cycle"], state="readonly", width=25)
        self.cb_startup_method.grid(row=0, column=1, sticky="w", padx=10)
        self.cb_startup_method.current(2) # Default IPD

        ttk.Label(self.tab_startup, text="Velocidad Máxima Eléctrica (MAX_SPEED [0x8E] Hz):").grid(row=1, column=0, sticky="w", pady=8)
        self.ent_max_speed = ttk.Entry(self.tab_startup, width=15)
        self.ent_max_speed.grid(row=1, column=1, sticky="w", padx=10)
        self.ent_max_speed.insert(0, "2604") # ~22320 RPM a 24V con 7 pares de polos

        ttk.Label(self.tab_startup, text="Corriente de Alineación / Arranque Lento [0x84]:").grid(row=2, column=0, sticky="w", pady=8)
        current_options = ["0.125 A", "0.25 A", "0.5 A", "1.0 A", "1.5 A", "2.0 A", "2.5 A", "3.0 A", "3.5 A", "4.0 A", "4.5 A", "5.0 A", "5.5 A", "6.0 A", "7.0 A", "8.0 A (Max)"]
        self.cb_align_curr = ttk.Combobox(self.tab_startup, values=current_options, state="readonly", width=25)
        self.cb_align_curr.grid(row=2, column=1, sticky="w", padx=10)
        self.cb_align_curr.set("5.0 A")

    def build_closedloop_tab(self):
        ttk.Label(self.tab_closedloop, text="Modo de Modulación PWM [0x88]:").grid(row=0, column=0, sticky="w", pady=8)
        self.cb_pwm_mode = ttk.Combobox(self.tab_closedloop, values=["Continuous Space Vector (Continua)", "Discontinuous Space Vector (Discontinua)"], state="readonly", width=35)
        self.cb_pwm_mode.grid(row=0, column=1, sticky="w", padx=10)
        self.cb_pwm_mode.current(0)

        ttk.Label(self.tab_closedloop, text="Frecuencia PWM de Salida [0x88]:").grid(row=1, column=0, sticky="w", pady=8)
        pwm_freqs = ["10 kHz", "15 kHz", "20 kHz", "25 kHz", "30 kHz", "35 kHz", "40 kHz", "45 kHz", "50 kHz", "55 kHz", "60 kHz", "65 kHz", "70 kHz", "75 kHz"]
        self.cb_pwm_freq = ttk.Combobox(self.tab_closedloop, values=pwm_freqs, state="readonly", width=25)
        self.cb_pwm_freq.grid(row=1, column=1, sticky="w", padx=10)
        self.cb_pwm_freq.set("40 kHz") # Ideal para motores rápidos a 24V

        self.chk_avs = ttk.Checkbutton(self.tab_closedloop, text="Habilitar Anti-Voltage Surge (AVS) - Previene picos al desacelerar")
        self.chk_avs.grid(row=2, column=0, columnspan=2, sticky="w", pady=10)
        self.chk_avs.state(['selected'])

        self.chk_overmod = ttk.Checkbutton(self.tab_closedloop, text="Habilitar Overmodulation (Mayor velocidad final)")
        self.chk_overmod.grid(row=3, column=0, columnspan=2, sticky="w", pady=5)
        self.chk_overmod.state(['selected'])

    def build_hardware_tab(self):
        ttk.Label(self.tab_hardware, text="Protección por Sobretensión VM (OVP [0xAC]):").grid(row=0, column=0, sticky="w", pady=8)
        self.cb_ovp_level = ttk.Combobox(self.tab_hardware, values=["32 V (Recomendado para 24V)", "20 V"], state="readonly", width=30)
        self.cb_ovp_level.grid(row=0, column=1, sticky="w", padx=10)
        self.cb_ovp_level.current(0)

        ttk.Label(self.tab_hardware, text="Salida del Regulador Buck (BUCK_SEL [0xAE]):").grid(row=1, column=0, sticky="w", pady=8)
        self.cb_buck_sel = ttk.Combobox(self.tab_hardware, values=["3.3 V", "5.0 V", "4.0 V", "5.7 V"], state="readonly", width=20)
        self.cb_buck_sel.grid(row=1, column=1, sticky="w", padx=10)
        self.cb_buck_sel.current(1) # 5.0V default

    def build_motor_tab(self):
        ttk.Label(self.tab_motor, text="Selecciona los valores basándote en las tablas del Datasheet del MCF8316A.", font=("Arial", 9, "italic")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))
        
        # Generar las 255 opciones del datasheet automáticamente con su aproximación física
        res_opts = ["0x00 (Auto-Medición MPET)"] + [f"0x{i:02X} (~ {i * (0.210 / 0x4D):.3f} Ω)" for i in range(1, 256)]
        ind_opts = ["0x00 (Auto-Medición MPET)"] + [f"0x{i:02X} (~ {i * (0.013 / 0x08):.4f} mH)" for i in range(1, 256)]
        bemf_opts = ["0x00 (Auto-Medición MPET)"] + [f"0x{i:02X} (~ {i * (5.6 / 0x21):.2f} mV/Hz)" for i in range(1, 256)]

        ttk.Label(self.tab_motor, text="Resistencia de Fase [0x8A]:").grid(row=1, column=0, sticky="w", pady=8)
        self.cb_res = ttk.Combobox(self.tab_motor, values=res_opts, state="readonly", width=35)
        self.cb_res.grid(row=1, column=1, sticky="w", padx=10)
        self.cb_res.current(0x4D) # Default a 0x4D

        ttk.Label(self.tab_motor, text="Inductancia de Fase [0x8A]:").grid(row=2, column=0, sticky="w", pady=8)
        self.cb_ind = ttk.Combobox(self.tab_motor, values=ind_opts, state="readonly", width=35)
        self.cb_ind.grid(row=2, column=1, sticky="w", padx=10)
        self.cb_ind.current(0x08) # Default a 0x08

        ttk.Label(self.tab_motor, text="Constante BEMF (Kv) [0x8C]:").grid(row=3, column=0, sticky="w", pady=8)
        self.cb_bemf = ttk.Combobox(self.tab_motor, values=bemf_opts, state="readonly", width=35)
        self.cb_bemf.grid(row=3, column=1, sticky="w", padx=10)
        self.cb_bemf.current(0x21) # Default a 0x21

    def build_pi_tab(self):
        ttk.Label(self.tab_pi, text="Ganancias del Lazo de Corriente [0x94]:", font=("Arial", 10, "bold")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 5))
        
        ttk.Label(self.tab_pi, text="Kp (Corriente):").grid(row=1, column=0, sticky="w", pady=5)
        self.ent_i_kp = ttk.Entry(self.tab_pi, width=15)
        self.ent_i_kp.grid(row=1, column=1, sticky="w", padx=10)
        self.ent_i_kp.insert(0, "100")
        
        ttk.Label(self.tab_pi, text="Ki (Corriente):").grid(row=2, column=0, sticky="w", pady=5)
        self.ent_i_ki = ttk.Entry(self.tab_pi, width=15)
        self.ent_i_ki.grid(row=2, column=1, sticky="w", padx=10)
        self.ent_i_ki.insert(0, "10")

        ttk.Label(self.tab_pi, text="Ganancias del Lazo de Velocidad [0x96]:", font=("Arial", 10, "bold")).grid(row=3, column=0, columnspan=2, sticky="w", pady=(15, 5))
        
        ttk.Label(self.tab_pi, text="Kp (Velocidad):").grid(row=4, column=0, sticky="w", pady=5)
        self.ent_s_kp = ttk.Entry(self.tab_pi, width=15)
        self.ent_s_kp.grid(row=4, column=1, sticky="w", padx=10)
        self.ent_s_kp.insert(0, "500")
        
        ttk.Label(self.tab_pi, text="Ki (Velocidad):").grid(row=5, column=0, sticky="w", pady=5)
        self.ent_s_ki = ttk.Entry(self.tab_pi, width=15)
        self.ent_s_ki.grid(row=5, column=1, sticky="w", padx=10)
        self.ent_s_ki.insert(0, "50")

    def build_run_tab(self):
        ttk.Label(self.tab_run, text="Controlador de Velocidad (Generador PWM vía Arduino)", font=("Arial", 10, "bold")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))
        ttk.Label(self.tab_run, text="Ajusta el ciclo de trabajo del PWM que el Arduino envía al pin SPEED del MCF8316A.", font=("Arial", 9, "italic")).grid(row=1, column=0, columnspan=2, sticky="w", pady=(0, 15))

        self.pwm_var = tk.DoubleVar(value=0)
        
        def update_pwm_lbl(val):
            self.lbl_pwm_val.config(text=f"{int(float(val))} %")
            
        def send_pwm_cmd():
            duty = int(self.pwm_var.get())
            self.log(f"\nIniciando PWM y enviando velocidad: {duty}%")
            try:
                # 1. Liberar freno de hardware (comando 'r')
                self.send_serial_cmd("r")
                # 2. Iniciar Timer1 de PWM (comando 's')
                self.send_serial_cmd("s")
                # 3. Fijar el ciclo de trabajo (comando 'v')
                resp = self.send_serial_cmd(f"v {duty}")
                self.log(resp.strip())
            except Exception as e:
                self.log(f"[ERROR] {str(e)}")

        def stop_pwm_cmd():
            self.pwm_var.set(0)
            update_pwm_lbl(0)
            self.log("\nDeteniendo PWM y aplicando freno de hardware...")
            try:
                # 1. Duty a 0
                self.send_serial_cmd("v 0")
                # 2. Detener Timer1 de PWM (comando 'x')
                self.send_serial_cmd("x")
                # 3. Aplicar freno de hardware (comando 'b')
                resp = self.send_serial_cmd("b")
                self.log(resp.strip())
            except Exception as e:
                self.log(f"[ERROR] {str(e)}")

        self.slider_pwm = ttk.Scale(self.tab_run, from_=0, to=100, orient="horizontal", variable=self.pwm_var, command=update_pwm_lbl, length=350)
        self.slider_pwm.grid(row=2, column=0, pady=10, padx=10, sticky="w")
        
        self.lbl_pwm_val = ttk.Label(self.tab_run, text="0 %", font=("Arial", 12, "bold"), foreground="#0055ff")
        self.lbl_pwm_val.grid(row=2, column=1, pady=10, sticky="w")
        
        ttk.Button(self.tab_run, text="⚡ Enviar Velocidad", command=send_pwm_cmd).grid(row=3, column=0, pady=20, padx=10, sticky="w")
        
        ttk.Button(self.tab_run, text="🛑 Detener Motor (Freno)", command=stop_pwm_cmd).grid(row=3, column=1, pady=20, sticky="w")

    def create_log_console(self):
        btn_frame = ttk.Frame(self, padding=5)
        btn_frame.pack(fill="x", padx=10)

        self.btn_read = ttk.Button(btn_frame, text="📥 Obtener Parámetros del Driver", command=self.read_from_device_thread)
        self.btn_read.pack(side="left", padx=5)

        self.btn_write = ttk.Button(btn_frame, text="🚀 Cargar Configuración Completa", command=self.write_to_device_thread)
        self.btn_write.pack(side="left", padx=5)

        self.btn_clear_fault = ttk.Button(btn_frame, text="🧹 Limpiar Fallas", command=self.clear_faults)
        self.btn_clear_fault.pack(side="left", padx=5)

        self.btn_eeprom = ttk.Button(btn_frame, text="💾 Quemar en EEPROM (No Volátil)", command=self.burn_eeprom_thread)
        self.btn_eeprom.pack(side="right", padx=5)

        console_frame = ttk.LabelFrame(self, text=" Consola de Comunicación Serial ", padding=5)
        console_frame.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        self.console = scrolledtext.ScrolledText(console_frame, height=10, bg="#1e1e1e", fg="#00ff00", font=("Consolas", 9))
        self.console.pack(fill="both", expand=True)
        self.log("Sistema listo. Conecta el Arduino y haz clic en 'Obtener Parámetros'.")

    def clear_faults(self):
        if not self.is_connected:
            messagebox.showwarning("Advertencia", "Conecta el Arduino primero.")
            return
        self.log("\nIntentando limpiar flags de falla (Comando 'c')...")
        try:
            resp = self.send_serial_cmd("c")
            self.log(resp.strip())
        except Exception as e:
            self.log(f"[ERROR] {str(e)}")

    def log(self, text):
        def safe_log():
            self.console.insert(tk.END, text + "\n")
            self.console.see(tk.END)
        self.after(0, safe_log)

    def send_serial_cmd(self, cmd):
        if not self.is_connected or not self.serial_conn:
            raise Exception("No hay conexión serie activa.")
        self.serial_conn.write((cmd + "\n").encode('utf-8'))
        time.sleep(0.1)
        response = ""
        while self.serial_conn.in_waiting > 0:
            response += self.serial_conn.read(self.serial_conn.in_waiting).decode('utf-8', errors='ignore')
        return response

    def read_from_device_thread(self):
        if not self.is_connected:
            messagebox.showwarning("Advertencia", "Conecta el Arduino primero.")
            return
        threading.Thread(target=self.read_from_device, daemon=True).start()

    def read_from_device(self):
        self.log("\n--- Leyendo registros del MCF8316A ---")
        addresses = [0x80, 0x82, 0x84, 0x86, 0x88, 0x8A, 0x8C, 0x8E, 0x90, 0x92, 0x94, 0x96, 0xAA, 0xAC, 0xAE]
        
        try:
            for addr in addresses:
                cmd = f"g {addr:05X}"
                resp = self.send_serial_cmd(cmd)
                self.log(f">> {cmd}\n{resp.strip()}")
                
                # Parse hex value from response if available
                for line in resp.splitlines():
                    if "0x" in line or "Valor" in line:
                        parts = line.split("0x")
                        if len(parts) > 1:
                            hex_str = parts[1].strip()[:8]
                            try:
                                self.reg_cache[addr] = int(hex_str, 16)
                            except ValueError:
                                pass
                time.sleep(0.05)
            
            self.after(0, self.update_gui_from_cache)
            self.log("--- Lectura completada exitosamente ---")
        except Exception as e:
            self.log(f"[ERROR] {str(e)}")

    def decode_pi_coeff(self, code, factor):
        exp = (code >> 8) & 0x03
        mant = code & 0xFF
        val = float(mant)
        if exp == 1: val *= 0.1
        elif exp == 2: val *= 0.01
        elif exp == 3: val *= 0.001
        return val * factor

    def encode_pi_coeff(self, target_val, inv_factor):
        if target_val <= 0.0: return 0
        normalized = target_val * inv_factor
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
                actual = mant / power
                err = abs(actual - normalized)
                if err < min_err:
                    min_err = err
                    best_exp = exp
                    best_mant = mant
        return (best_exp << 8) | best_mant

    def update_gui_from_cache(self):
        current_options = self.cb_ilimit['values']
        
        # FAULT_CONFIG1 (0x90): ILIMIT [30:27], HW_LOCK [26:23], SW_LOCK [22:19]
        val_90 = self.reg_cache.get(0x90, 0)
        ilimit_code = (val_90 >> 27) & 0x0F
        hwlock_code = (val_90 >> 23) & 0x0F
        swlock_code = (val_90 >> 19) & 0x0F
        if ilimit_code < len(current_options): self.cb_ilimit.set(current_options[ilimit_code])
        if hwlock_code < len(current_options): self.cb_hwlock.set(current_options[hwlock_code])
        if swlock_code < len(current_options): self.cb_swlock.set(current_options[swlock_code])

        # MOTOR_STARTUP2 (0x86): OL_ILIMIT [30:27]
        val_86 = self.reg_cache.get(0x86, 0)
        ol_code = (val_86 >> 27) & 0x0F
        if ol_code < len(current_options): self.cb_ollimit.set(current_options[ol_code])

        # PERI_CONFIG1 (0xAA): BUS_CURRENT_LIMIT [25:22], BUS_EN [21]
        val_AA = self.reg_cache.get(0xAA, 0)
        bus_code = (val_AA >> 22) & 0x0F
        bus_en = (val_AA >> 21) & 0x01
        if bus_code < len(current_options): self.cb_buslimit.set(current_options[bus_code])
        if bus_en:
            self.chk_bus_en.state(['selected'])
        else:
            self.chk_bus_en.state(['!selected'])

        # CLOSED_LOOP2 (0x8A): RES [15:8], IND [7:0]
        val_8A = self.reg_cache.get(0x8A, 0)
        res_val = (val_8A >> 8) & 0xFF
        ind_val = val_8A & 0xFF
        self.cb_res.current(res_val)
        self.cb_ind.current(ind_val)

        # CLOSED_LOOP3 (0x8C): BEMF [30:23], C_KP [22:13], C_KI [12:3], S_KP(MSB) [2:0]
        val_8C = self.reg_cache.get(0x8C, 0)
        bemf_val = (val_8C >> 23) & 0xFF
        self.cb_bemf.current(bemf_val)
        
        curr_kp_code = (val_8C >> 13) & 0x3FF
        curr_ki_code = (val_8C >> 3) & 0x3FF
        s_kp_msb = val_8C & 0x07

        # CLOSED_LOOP4 (0x8E): S_KP(LSB) [30:24], S_KI [23:14], MAX_SPEED [13:0]
        val_8E = self.reg_cache.get(0x8E, 0)
        max_speed_reg = val_8E & 0x3FFF
        self.ent_max_speed.delete(0, tk.END)
        self.ent_max_speed.insert(0, str(max_speed_reg))
        
        s_kp_lsb = (val_8E >> 24) & 0x7F
        speed_kp_code = (s_kp_msb << 7) | s_kp_lsb
        speed_ki_code = (val_8E >> 14) & 0x3FF

        # Decode PI values and set UI
        c_kp = self.decode_pi_coeff(curr_kp_code, 1.0)
        c_ki = self.decode_pi_coeff(curr_ki_code, 1.0)
        s_kp = self.decode_pi_coeff(speed_kp_code, 0.01)
        s_ki = self.decode_pi_coeff(speed_ki_code, 0.1)

        self.ent_i_kp.delete(0, tk.END); self.ent_i_kp.insert(0, f"{c_kp:.4f}".rstrip('0').rstrip('.'))
        self.ent_i_ki.delete(0, tk.END); self.ent_i_ki.insert(0, f"{c_ki:.4f}".rstrip('0').rstrip('.'))
        self.ent_s_kp.delete(0, tk.END); self.ent_s_kp.insert(0, f"{s_kp:.4f}".rstrip('0').rstrip('.'))
        self.ent_s_ki.delete(0, tk.END); self.ent_s_ki.insert(0, f"{s_ki:.4f}".rstrip('0').rstrip('.'))

    def write_to_device_thread(self):
        if not self.is_connected:
            messagebox.showwarning("Advertencia", "Conecta el Arduino primero.")
            return
        threading.Thread(target=self.write_to_device, daemon=True).start()

    def write_to_device(self):
        self.log("\n--- Escribiendo configuraciones al MCF8316A ---")
        try:
            # Map GUI selections to bit fields
            curr_map = {
                "0.125 A": 0, "0.25 A": 1, "0.5 A": 2, "1.0 A": 3,
                "1.5 A": 4, "2.0 A": 5, "2.5 A": 6, "3.0 A": 7,
                "3.5 A": 8, "4.0 A": 9, "4.5 A": 10, "5.0 A": 11,
                "5.5 A": 12, "6.0 A": 13, "7.0 A": 14, "8.0 A (Max)": 15
            }
            
            c_code = curr_map.get(self.cb_ilimit.get(), 15)
            hw_code = curr_map.get(self.cb_hwlock.get(), 15)
            sw_code = curr_map.get(self.cb_swlock.get(), 15)
            ol_code = curr_map.get(self.cb_ollimit.get(), 15)
            bus_code = curr_map.get(self.cb_buslimit.get(), 15)
            bus_en = 'selected' in self.chk_bus_en.state()

            # Leer cache actual o defaults para aplicar Read-Modify-Write seguro
            reg_90 = self.reg_cache.get(0x90, 0x01060106)
            reg_86 = self.reg_cache.get(0x86, 0x0306600C)
            reg_AA = self.reg_cache.get(0xAA, 0x40000000)
            reg_8A = self.reg_cache.get(0x8A, 0)
            reg_8C = self.reg_cache.get(0x8C, 0)
            reg_8E = self.reg_cache.get(0x8E, 0)
            
            # 1. FAULT_CONFIG1 (0x90)
            reg_90 &= ~0x78000000 # Limpiar ILIMIT
            reg_90 |= (c_code << 27)
            reg_90 &= ~0x07800000 # Limpiar HW_LOCK_ILIMIT
            reg_90 |= (hw_code << 23)
            reg_90 &= ~0x00780000 # Limpiar LOCK_ILIMIT
            reg_90 |= (sw_code << 19)

            # 2. MOTOR_STARTUP2 (0x86)
            reg_86 &= ~0x78000000 # Limpiar OL_ILIMIT
            reg_86 |= (ol_code << 27)

            # 3. PERI_CONFIG1 (0xAA)
            reg_AA &= ~0x03C00000 # Limpiar BUS_CURRENT_LIMIT
            reg_AA |= (bus_code << 22)
            if bus_en:
                reg_AA |= 0x00200000 # Habilitar
            else:
                reg_AA &= ~0x00200000 # Deshabilitar
                
            # 4. CLOSED_LOOP2 (0x8A)
            r_val = self.cb_res.current() & 0xFF
            l_val = self.cb_ind.current() & 0xFF
            reg_8A &= ~0x0000FFFF
            reg_8A |= (r_val << 8) | l_val

            # 5. CLOSED_LOOP3 (0x8C)
            bemf_val = self.cb_bemf.current() & 0xFF
            curr_kp = self.encode_pi_coeff(float(self.ent_i_kp.get()), 1.0)
            curr_ki = self.encode_pi_coeff(float(self.ent_i_ki.get()), 1.0)
            speed_kp = self.encode_pi_coeff(float(self.ent_s_kp.get()), 100.0)
            
            reg_8C &= ~0x7FFFFFFF # Limpiar bits 30:0, mantener paridad
            reg_8C |= (bemf_val << 23)
            reg_8C |= (curr_kp << 13)
            reg_8C |= (curr_ki << 3)
            reg_8C |= ((speed_kp >> 7) & 0x07) # 3 bits MSB de speed_kp

            # 6. CLOSED_LOOP4 (0x8E)
            speed_ki = self.encode_pi_coeff(float(self.ent_s_ki.get()), 10.0)
            max_spd = int(self.ent_max_speed.get()) & 0x3FFF
            
            reg_8E &= ~0x7FFFFFFF
            reg_8E |= ((speed_kp & 0x7F) << 24) # 7 bits LSB de speed_kp
            reg_8E |= (speed_ki << 14)
            reg_8E |= max_spd

            commands = [
                (0x90, reg_90),
                (0x86, reg_86),
                (0xAA, reg_AA),
                (0x8A, reg_8A),
                (0x8C, reg_8C),
                (0x8E, reg_8E)
            ]

            for addr, val in commands:
                cmd = f"w {addr:05X} {val:08X}"
                resp = self.send_serial_cmd(cmd)
                self.log(f">> {cmd}\n{resp.strip()}")
                time.sleep(0.05)

            self.log("--- ¡Configuración cargada con éxito en la RAM del chip! ---")
            self.after(0, lambda: messagebox.showinfo("Éxito", "Los parámetros fueron enviados al driver. (Haz clic en 'Obtener Parámetros' para verificar)"))
        except Exception as e:
            self.log(f"[ERROR] {str(e)}")

    def burn_eeprom_thread(self):
        if not self.is_connected:
            messagebox.showwarning("Advertencia", "Conecta el Arduino primero.")
            return
            
        if not messagebox.askyesno("Confirmar", "¿Deseas quemar permanentemente estos ajustes en la EEPROM no volátil del MCF8316A?"):
            return

        threading.Thread(target=self.burn_eeprom, daemon=True).start()

    def burn_eeprom(self):
        self.log("\n--- Guardando configuración en EEPROM no volátil ---")
        try:
            # According to datasheet section 7.6.1.1: Write 0x8A500000 into register 0xEA
            cmd = "w 000EA 8A500000"
            resp = self.send_serial_cmd(cmd)
            self.log(f">> {cmd}\n{resp.strip()}")
            self.log("Esperando 100ms para que se complete la escritura en EEPROM...")
            time.sleep(0.2)
            self.log("--- ¡EEPROM actualizada de forma permanente! ---")
            self.after(0, lambda: messagebox.showinfo("Completado", "Configuración grabada en la memoria no volátil del chip."))
        except Exception as e:
            self.log(f"[ERROR] {str(e)}")

if __name__ == "__main__":
    app = MCF8316AConfigurator()
    app.mainloop()