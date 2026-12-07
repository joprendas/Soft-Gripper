"""LeArm AI: interfaz unificada, posiciones enseñadas y planificación interna.
Ejecutar con --validar para verificar los cuatro planes sin conexión al robot.
"""

import time
import math
import tkinter as tk
from tkinter import ttk, messagebox

import sys


ARTICULACIONES = {
    2: ("Giro de muñeca", 127, 869),
    3: ("Flexión de muñeca", 126, 763),
    4: ("Codo", 122, 730),
    5: ("Hombro", 220, 884),
    6: ("Giro de base", 129, 869),
}
DURACION_HOME = 3000
INTERVALO_BARRAS_MS = 60
DURACION_BARRAS_MS = 100
LECTURA_TRAS_BARRAS_MS = 300
ESPERA_OBJETO_MS = 5000
REPETICIONES_ACOMODO = 5
ID4_ACOMODO = 400
ID2_ACOMODO_MIN = ARTICULACIONES[2][1]
ID2_ACOMODO_MAX = ARTICULACIONES[2][2]
DURACION_ACOMODO_MS = 350  # duración por movimiento simultáneo
TOLERANCIA_RETORNO_HOME = 10  # tolerancia de retorno a HOME
REINTENTOS_RETORNO = 2  # reintentos de lectura/posicionamiento por etapa
CMD_BOMBA = 14
FIRMWARE_BOMBA = 3
BOMBA_RENOVACION_MS = 3000
TOLERANCIA_DEPOSITO_BOMBA = 10  # solo se verifica la llegada a depósito
INTENTOS_LECTURA_BOMBA = 3  # incluye la primera solicitud
INTENTOS_MANDO_BOMBA = 3  # incluye el primer envío
ESTABILIZACION_BOMBA_MS = 400  # margen adicional antes de accionar la bomba o verificar depósito
REINTENTO_BOMBA_MS = 250
TIMEOUT_BOMBA_S = 2.0
MARGEN_MOVIMIENTO_MS = 100  # margen de comunicación, no confirmación de llegada

# Posiciones enseñadas físicamente: orden ID2, ID3, ID4, ID5, ID6.
IDS = (2, 3, 4, 5, 6)
IDS_TRAYECTORIA = (6, 5, 4, 3, 2)
HOME = dict(zip(IDS, (127, 170, 175, 301, 500)))
APROX_DEPOSITO = (127, 170, 238, 428, 501)
DEPOSITO = (127, 171, 218, 478, 502)
# Poses del nuevo campo lateral, sin modificar el campo superior.
APROX_DEPOSITO_LATERAL = (127, 538, 180, 593, 497)
DEPOSITO_LATERAL = (127, 537, 275, 690, 508)
RETIRADAS_LATERALES = {
    'Izquierdo': (127, 538, 180, 593, 580),
    'Derecho': (127, 538, 180, 593, 420),
}


def puntos_deposito(agarre):
    if agarre == 'Lateral':
        return APROX_DEPOSITO_LATERAL, DEPOSITO_LATERAL
    return APROX_DEPOSITO, DEPOSITO

PUNTOS = {
    ('Superior', 'Izquierdo'): ((127, 128, 359, 602, 647), (127, 137, 358, 750, 643)),
    ('Superior', 'Derecho'): ((127, 127, 359, 600, 354), (127, 133, 356, 750, 353)),
    ('Lateral', 'Derecho'): ((127, 537, 124, 652, 420), (127, 750, 190, 813, 420)),
    ('Lateral', 'Izquierdo'): ((127, 537, 124, 652, 580), (127, 750, 190, 813, 580)),
}
B, C, D, L = 28.9, 103.4, 89.0, 100.0
DURACION_LIBRE_MS = 3000
PUNTOS_LINEALES = 6
DURACION_LINEAL_MS = 1000
AVISO_HOME = 5
LIMITE_DESVIO_HOME = 25
ERROR_MAX_MM = 2.0
# Límites de la caja (mm): ((xmin,xmax),(ymin,ymax),(zmin,zmax)).
CAJA_SUPERIOR = ((60,140),(-40,40),(0,80))
# El campo lateral cambió. No se conocen los límites físicos de la nueva caja.
# No usar la caja anterior para validar este campo. Completar al medirla.
CAJA_LATERAL = None


def efectivos(s):
    # El firmware recorta objetivos, no lecturas; se conservan los datos enseñados.
    return tuple(max(125, min(875, v)) for v in s)


def angulos(s):
    a, b, c, d, e = s
    return tuple(map(math.radians, ((e-129)*180/740-90, (884-d)*180/664,
                 (c-122)*180/608-90, (b-763)*180/637, (a-127)*180/742)))


def unidades(q):
    a, b, c, d, e = map(math.degrees, q)
    return (127+e*742/180, 763+d*637/180, 122+(c+90)*608/180,
            884-b*664/180, 129+(a+90)*740/180)


def puntos_modelo(q):
    a, b, c, d, _ = q
    psi = b+c+d
    r = C*math.cos(b)
    z = B+C*math.sin(b)
    w = r+D*math.cos(b+c)
    h = z+D*math.sin(b+c)
    t = w-L*math.sin(psi)
    def p(radio, altura):
        return (radio*math.cos(a), radio*math.sin(a), altura)
    return [(0.,0.,0.), (0.,0.,B), p(r,z), p(w,h), p(t,h+L*math.cos(psi))]


def cinematica_directa(q):
    return puntos_modelo(q)[-1]


def interpolar(a, b, u):
    return tuple(x+(y-x)*u for x,y in zip(a,b))


def inversa(p, psi, giro):
    # Eje +Z5 y rama negativa del codo, iguales al modelo de MATLAB.
    x, y, z = p
    a = math.atan2(y,x)
    r = math.hypot(x,y)+L*math.sin(psi)
    h = z-L*math.cos(psi)-B
    k = (r*r+h*h-C*C-D*D)/(2*C*D)
    if abs(k)>1+1e-10:
        return None
    c = -math.acos(max(-1.,min(1.,k)))
    b = math.atan2(h,r)-math.atan2(D*math.sin(c),C+D*math.cos(c))
    q = (a,b,c,psi-b-c,giro)
    for i,v in zip(IDS,unidades(q)):
        _,lo,hi = ARTICULACIONES[i]
        if not max(lo,125)-1e-7 <= v <= min(hi,875)+1e-7:
            return None
    return q


def solucion_lineal(p, psi, giro):
    # Interpolar orientación; si el codo alcanza su límite, variar solo psi
    # lo mínimo posible (malla de 0.1 grados, hasta +/-30 grados).
    q = inversa(p,psi,giro)
    if q is not None:
        return q
    for n in range(1,301):
        for signo in (-1,1):
            q = inversa(p,psi+math.radians(signo*n/10),giro)
            if q is not None:
                return q
    raise ValueError('No existe solución intermedia dentro de los límites de los servos.')


def error_recta(p,a,b):
    v = tuple(y-x for x,y in zip(a,b))
    den = sum(x*x for x in v)
    u = max(0., min(1.,sum((x-y)*d for x,y,d in zip(p,a,v))/den)) if den else 0.
    return math.dist(p,interpolar(a,b,u))


def revisar_geometria(q, limites_caja=CAJA_SUPERIOR):
    # Modelo de ejes: no incluye el volumen de piezas, manguera ni objeto.
    p = puntos_modelo(q)
    suelo = min(x[2] for x in p)
    caja = float('inf')
    if limites_caja is not None:
        (xmin,xmax),(ymin,ymax),(zmin,zmax) = limites_caja
        for a,b in zip(p,p[1:]):
            for j in range(41):
                x,y,z = interpolar(a,b,j/40)
                caja = min(caja, math.sqrt(max(xmin-x,x-xmax,0)**2+
                            max(ymin-y,y-ymax,0)**2+max(zmin-z,z-zmax,0)**2))
    return suelo,caja


def planificar(agarre, lado, n=6, ms_lineal=1000, ms_libre=3000, inicio=None,
               desde_predeposito=False, terminar_home=True, pasar_retirada=False):
    if not 3<=n<=30 or not 500<=ms_lineal<=10000 or not 500<=ms_libre<=10000:
        raise ValueError('Usa 3–30 órdenes lineales y duraciones de 500–10000 ms.')
    ap, rec = PUNTOS[(agarre,lado)]
    home = tuple(HOME[i] for i in IDS)
    pre, dep = puntos_deposito(agarre)
    limites_caja = CAJA_LATERAL if agarre == "Lateral" else CAJA_SUPERIOR
    retirada = RETIRADAS_LATERALES[lado] if agarre == 'Lateral' else ap
    origen = pre if desde_predeposito else home
    nodos = [origen,ap,rec,retirada,pre,dep,pre,home]
    nombres = ['HOME → aproximación','Aproximación → recolección',
               'Recolección → aproximación','Aproximación → predepósito',
               'Predepósito → depósito','Depósito → predepósito','Predepósito → HOME']
    if agarre == 'Lateral':
        nombres[2] = 'Recolección → retirada'
        nombres[3] = 'Retirada → predepósito'
    if desde_predeposito:
        nombres[0] = 'Predepósito → aproximación'
    tipos_lineales = [False, True, True, False, True, False, False]
    # Solo en continuo lateral: pasar por la retirada del lado de destino
    # antes de aproximarse al objeto. Ambos tramos de entrada son libres.
    if pasar_retirada and agarre == 'Lateral':
        nodos.insert(1, retirada)
        nombres[0] = ('Predepósito' if desde_predeposito else 'HOME') + ' → retirada'
        nombres.insert(1, 'Retirada → aproximación')
        tipos_lineales.insert(0, False)
    if not terminar_home:
        nodos.pop()
        nombres.pop()
        tipos_lineales.pop()
    comandos, etiquetas, avisos = [], [], []
    error_max = 0.; suelo_min = 0.; caja_min = float('inf')
    for i,(a,b) in enumerate(zip(nodos,nodos[1:])):
        for punto in (a,b):
            for id_,v in zip(IDS,punto):
                _,lo,hi = ARTICULACIONES[id_]
                if not lo<=v<=hi:
                    raise ValueError(f'{nombres[i]}: ID{id_} fuera de calibración.')
        if efectivos(a)!=a or efectivos(b)!=b:
            aviso = 'El firmware recorta ID4 de la aproximación lateral a 125; se conserva y transmite el valor enseñado.'
            if aviso not in avisos: avisos.append(aviso)
        qa,qb = angulos(efectivos(a)),angulos(efectivos(b))
        if i==0 and inicio is not None:
            qa=angulos(tuple(inicio[k] for k in IDS))
        pa,pb = cinematica_directa(qa),cinematica_directa(qb)
        lineal = tipos_lineales[i]
        # Se generan n órdenes (no se repite el punto inicial). Si no alcanza
        # 2 mm de precisión, se exige que el usuario aumente n explícitamente.
        destinos = []
        if lineal:
            for j in range(1,n+1):
                u=j/n; t=3*u*u-2*u*u*u
                if j==n:
                    destino=b
                else:
                    try:
                        q=solucion_lineal(interpolar(pa,pb,t),
                            sum(qa[1:4])+(sum(qb[1:4])-sum(qa[1:4]))*t,
                            qa[4]+(qb[4]-qa[4])*t)
                    except ValueError as e:
                        raise ValueError(f'{nombres[i]}, punto {j}/{n}: {e}') from e
                    destino=tuple(round(v) for v in unidades(q))
                destinos.append(destino)
        else:
            destinos=[b]
        anterior=qa
        err_tramo=0.
        for j,destino in enumerate(destinos,1):
            siguiente=angulos(efectivos(destino))
            # Simula interpolación articular simultánea entre órdenes, incluyendo redondeo.
            for k in range(21):
                q=interpolar(anterior,siguiente,k/20)
                suelo,caja=revisar_geometria(q,limites_caja)
                suelo_min=min(suelo_min,suelo); caja_min=min(caja_min,caja)
                if lineal:
                    err_tramo=max(err_tramo,error_recta(cinematica_directa(q),pa,pb))
            anterior=siguiente
            comandos.append((dict(zip(IDS,destino)),ms_lineal if lineal else ms_libre))
            etiquetas.append(f'Tramo {i+1}/{len(nombres)} · {nombres[i]} · {"Lineal" if lineal else "Libre"} {j}/{len(destinos)}')
        error_max=max(error_max,err_tramo)
        if lineal and err_tramo>ERROR_MAX_MM:
            if agarre != 'Lateral' or err_tramo > 5.0:
                raise ValueError(f'{nombres[i]}: error rectilíneo estimado {err_tramo:.2f} mm. Revisa el número de órdenes y la geometría.')
            avisos.append(f'{nombres[i]}: recta aproximada, desviación {err_tramo:.2f} mm (límite nominal 2 mm).')
    if suelo_min < -0.1:
        if agarre != 'Lateral':
            raise ValueError(f'El modelo detecta Z={suelo_min:.2f} mm bajo el suelo.')
        avisos.append(f'El modelo sitúa un eje del brazo a Z={suelo_min:.2f} mm. Comprueba físicamente las holguras; el modelo no coincide plenamente con el montaje.')
    if limites_caja is None:
        avisos.append('Campo lateral nuevo: caja sin coordenadas medidas. No se ha validado la distancia a la caja; comprobar físicamente toda la trayectoria y las holguras.')
    if caja_min<2:
        raise ValueError(f'El modelo detecta una distancia mínima a la caja de {caja_min:.2f} mm. Trayectoria bloqueada.')
    return comandos,etiquetas,avisos,error_max,suelo_min,caja_min


def acciones_ciclo(plan, lado):
    """Insertar esperas y acomodo articular después de retornar del depósito."""
    acciones = []
    for i, ((objetivos, ms), etiqueta) in enumerate(zip(plan[0], plan[1])):
        acciones.append((objetivos, ms, f"{lado} · {etiqueta}"))
        tramo = etiqueta.split(' · ', 1)[0]
        ultimo = i+1 == len(plan[1]) or plan[1][i+1].split(' · ',1)[0] != tramo
        nombre = etiqueta.split(' · ')[1]
        if ultimo and nombre in ('Aproximación → recolección', 'Predepósito → depósito'):
            punto = 'Recolección' if nombre == 'Aproximación → recolección' else 'Depósito'
            acciones.append((None, ESPERA_OBJETO_MS, f'{lado} · {punto} · Espera de 5 s'))
        if ultimo and nombre == 'Depósito → predepósito':
            # La bomba ya recibió OFF en depósito. ID2 e ID4 se mueven
            # juntos; ID3, ID5 e ID6 mantienen el predepósito.
            pre = dict(objetivos)
            bajo = pre.copy()
            bajo[2] = ID2_ACOMODO_MIN
            alto = pre.copy()
            alto[2] = ID2_ACOMODO_MAX
            alto[4] = ID4_ACOMODO
            for pose in (bajo, alto):
                for id_ in (2, 4):
                    _, lo, hi = ARTICULACIONES[id_]
                    if not max(125, lo) <= pose[id_] <= min(875, hi):
                        raise ValueError(f"ID{id_} de acomodo fuera de límites")
            caja = CAJA_LATERAL if tuple(pre[k] for k in IDS) == APROX_DEPOSITO_LATERAL else CAJA_SUPERIOR
            # Verificar los tres enlaces: entrada, oscilación y regreso.
            for a, b in ((pre, bajo), (bajo, alto), (bajo, pre)):
                qa, qb = (angulos(tuple(p[k] for k in IDS)) for p in (a, b))
                for k in range(41):
                    suelo, distancia = revisar_geometria(interpolar(qa, qb, k/40), caja)
                    if suelo < -0.1 or distancia < 2:
                        raise ValueError("El modelo detecta una posible colisión durante el acomodo")
            acciones.append((bajo.copy(), DURACION_ACOMODO_MS,
                            f'{lado} · Acomodo · Preparar ID2={ID2_ACOMODO_MIN}'))
            for vuelta in range(1, REPETICIONES_ACOMODO+1):
                acciones.append((alto.copy(), DURACION_ACOMODO_MS,
                                f'{lado} · Acomodo {vuelta}/{REPETICIONES_ACOMODO} · ID4={ID4_ACOMODO}, ID2={ID2_ACOMODO_MAX}'))
                acciones.append((bajo.copy(), DURACION_ACOMODO_MS,
                                f'{lado} · Acomodo {vuelta}/{REPETICIONES_ACOMODO} · ID4={pre[4]}, ID2={ID2_ACOMODO_MIN}'))
            acciones.append((pre.copy(), DURACION_ACOMODO_MS,
                            f'{lado} · Acomodo · Restaurar predepósito'))
    return acciones


def planificar_continuo(agarre, n=6, ms_lineal=1000, ms_libre=3000, inicio=None):
    """Inicio desde HOME, dos lados repetibles desde predepósito y salida validada."""
    pasar_retirada = agarre == 'Lateral'
    derecho = planificar(agarre, 'Derecho', n, ms_lineal, ms_libre,
                         inicio=inicio, terminar_home=False, pasar_retirada=pasar_retirada)
    izquierdo = planificar(agarre, 'Izquierdo', n, ms_lineal, ms_libre,
                           desde_predeposito=True, terminar_home=False,
                           pasar_retirada=pasar_retirada)
    repetir_derecho = planificar(agarre, 'Derecho', n, ms_lineal, ms_libre,
                                 desde_predeposito=True, terminar_home=False,
                                 pasar_retirada=pasar_retirada)
    # Validar la salida por el mismo tramo libre que ya existía en V3.
    salida = planificar(agarre, 'Izquierdo', n, ms_lineal, ms_libre,
                        desde_predeposito=True, terminar_home=True,
                        pasar_retirada=pasar_retirada)
    regreso = (salida[0][-1][0], salida[0][-1][1], 'Regreso a HOME')
    return derecho, izquierdo, repetir_derecho, regreso


FONDO = "#101923"
TARJETA = "#192633"
TEXTO = "#EDF4F8"
SUAVE = "#9CB0BF"
ACENTO = "#58D7BB"




class InterfazLeArm:

    SENTIDO_SERVOS = {
    6: "medio",
    5: "inverso",
    4: "medio",
    3: "inverso",
    2: "normal",
    }
        
    def __init__(self, ventana):
        self.ventana = ventana
        self.conexion = None
        self.bomba_activa = False
        self.tarea_bomba = None
        self.bomba_pedida = None
        self.bomba_confirmada_indice = None
        self.intentos_lectura_bomba = 0
        self.intentos_mando_bomba = 0
        self.tarea = None
        self.movimiento_tarea = None
        self.tipo_servo = None
        self.consulta_pendiente = None
        self.fase_inicio = None
        self.listo = False
        self.posiciones = {}
        self.respuesta = bytearray()
        self.limite = 0
        self.filas = {}
        self.secuencia_activa = False
        self.repetir_secuencia = False
        self.detener_solicitado = False
        self.tarea_secuencia = None
        self.indice_secuencia = 0
        self.ciclos_completados = 0
        self.posicion_activa = False
        self.posicion_detener = False
        self.tarea_posicion = None
        self.indice_posicion = 0
        self.agarre_posicion = tk.StringVar(value="Superior")
        self.lado_posicion = tk.StringVar(value="Derecho")
        self.duracion_posicion = tk.StringVar(value=str(DURACION_LINEAL_MS))
        self.numero_lineal = tk.StringVar(value=str(PUNTOS_LINEALES))
        self.duracion_libre = tk.StringVar(value=str(DURACION_LIBRE_MS))
        self.verificar_home_final = False
        for variable in (self.agarre_posicion, self.lado_posicion, self.duracion_posicion,
                         self.numero_lineal, self.duracion_libre):
            variable.trace_add('write', self.invalidar_plan)
        self.estado_posicion = tk.StringVar(value="Preparado para iniciar")
        self.info_plan = tk.StringVar(value="Trayectoria pendiente")
        self.instante_lectura = None
        self.inicio_posicion_pendiente = False
        self.estado_secuencia = tk.StringVar(value="Preparado para iniciar")
        self.agarre_continuo = tk.StringVar(value="Superior")
        self.info_continuo = tk.StringVar(value="Trayectoria pendiente")
        self.modo_ejecucion = "especifica"
        self.pausa_solicitada = False
        self.pausado = False
        self.fase_orden = None
        self.fin_espera = None
        self.espera_restante = None
        self.planes_ciclo = []
        self.lado_indice = 0
        self.reintentos_retorno = 0
        self.ciclos_estado = tk.StringVar(value="Ciclos completos: 0")
        self.actualizando_barras = False
        self.en_vivo = False
        self.objetivos_pendientes = {}
        self.tarea_envio = None
        self.tarea_reposo = None
        self.ultimo_envio_barras = 0.0
        self.duracion_conjunta = tk.StringVar(value="1000")
        self.puerto = tk.StringVar(value="COM3")
        self.estado = tk.StringVar(value="Desconectado")
        self.resumen_conexion = tk.StringVar(value="Conecta el robot para comenzar")
        self.datos = tk.StringVar(value="USB serial · 9600 baudios")
        self.home_estado = tk.StringVar(value="Pendiente de conexión")
        self.mostrar_registro = tk.BooleanVar(value=False)
        ventana.title("LeArm · Centro de control")
        ancho = min(1120, ventana.winfo_screenwidth() - 60)
        alto = min(780, ventana.winfo_screenheight() - 100)
        ventana.geometry(f"{ancho}x{alto}")
        ventana.minsize(960, 640)
        ventana.configure(bg=FONDO)
        ventana.protocol("WM_DELETE_WINDOW", self.cerrar)
        self.configurar_estilo()
        self.crear_interfaz()
        self.actualizar_puertos()
        self.habilitar_controles()
        self.mostrar_inicio()

    def configurar_estilo(self):
        estilo = ttk.Style(self.ventana)
        estilo.theme_use("clam")
        estilo.configure(".", font=("Segoe UI", 10), background=FONDO, foreground=TEXTO)
        estilo.configure("TFrame", background=FONDO)
        estilo.configure("Card.TFrame", background=TARJETA)
        estilo.configure("Side.TFrame", background="#0B131C")
        estilo.configure("TLabel", background=FONDO, foreground=TEXTO)
        estilo.configure("Muted.TLabel", foreground=SUAVE)
        estilo.configure("Title.TLabel", font=("Segoe UI", 25, "bold"))
        estilo.configure("Card.TLabel", background=TARJETA)
        estilo.configure("CardMuted.TLabel", background=TARJETA, foreground=SUAVE)
        estilo.configure("CardTitle.TLabel", background=TARJETA, font=("Segoe UI", 13, "bold"))
        estilo.configure("Accent.TLabel", background=TARJETA, foreground=ACENTO, font=("Segoe UI", 16, "bold"))
        estilo.configure("Side.TLabel", background="#0B131C")
        estilo.configure("SideMuted.TLabel", background="#0B131C", foreground=SUAVE)
        estilo.configure("TButton", background="#293E50", foreground=TEXTO, borderwidth=0, padding=(13, 9))
        estilo.map("TButton", background=[("disabled", "#1D2B37"), ("active", "#355469")], foreground=[("disabled", "#6D8190")])
        estilo.configure("Accent.TButton", background=ACENTO, foreground="#09251D", font=("Segoe UI", 10, "bold"))
        estilo.map("Accent.TButton", background=[("disabled", "#263F42"), ("active", "#86E5CF")], foreground=[("disabled", "#809C9C")])
        estilo.configure("TCombobox", fieldbackground="#233646", background="#293E50", foreground=TEXTO, arrowcolor=TEXTO, padding=5)
        estilo.map("TCombobox", fieldbackground=[("readonly", "#233646"), ("disabled", "#1D2B37")], foreground=[("disabled", SUAVE), ("readonly", TEXTO)])
        estilo.configure("TSpinbox", fieldbackground="#233646", background="#293E50", foreground=TEXTO, arrowcolor=TEXTO, padding=5)
        estilo.map("TSpinbox", fieldbackground=[("disabled", "#1D2B37")], foreground=[("disabled", "#6D8190")])
        estilo.configure("Horizontal.TScale", background=TARJETA, troughcolor="#293E50", sliderthickness=16, borderwidth=0)
        estilo.map("Horizontal.TScale", background=[("active", ACENTO)])
        estilo.configure("TCheckbutton", background=FONDO, foreground=SUAVE)
        estilo.map("TCheckbutton", background=[("active", FONDO)])
        estilo.configure("Treeview", background=TARJETA, fieldbackground=TARJETA, foreground=TEXTO, rowheight=29, borderwidth=0)
        estilo.configure("Treeview.Heading", background="#293E50", foreground=TEXTO, font=("Segoe UI", 9, "bold"), padding=7)
        estilo.map("Treeview", background=[("selected", "#28564F")], foreground=[("selected", TEXTO)])
        estilo.configure("Run.Horizontal.TProgressbar", background=ACENTO, troughcolor="#293E50", borderwidth=0)
        self.ventana.option_add("*TCombobox*Listbox.background", TARJETA)
        self.ventana.option_add("*TCombobox*Listbox.foreground", TEXTO)
        self.ventana.option_add("*TCombobox*Listbox.selectBackground", "#355469")

    def crear_interfaz(self):
        self.ventana.columnconfigure(0, weight=1)
        self.ventana.rowconfigure(0, weight=1)
        cuerpo = ttk.Frame(self.ventana)
        cuerpo.grid(row=0, column=0, sticky="nsew")
        cuerpo.columnconfigure(1, weight=1)
        cuerpo.rowconfigure(0, weight=1)
        lateral = ttk.Frame(cuerpo, style="Side.TFrame", padding=(20, 28), width=180)
        lateral.grid(row=0, column=0, sticky="ns")
        lateral.grid_propagate(False)
        lateral.columnconfigure(0, weight=1)
        lateral.rowconfigure(6, weight=1)
        ttk.Label(lateral, text="LeArm", style="Side.TLabel", font=("Segoe UI", 26, "bold")).grid(row=0, column=0, sticky="w", pady=(0, 20))
        self.nav_inicio = ttk.Button(lateral, text="Menú principal", command=self.mostrar_inicio)
        self.nav_inicio.grid(row=2, column=0, sticky="ew", pady=5)
        self.nav_continuo = ttk.Button(lateral, text="Modo Continuo", command=self.mostrar_continuo)
        self.nav_continuo.grid(row=3, column=0, sticky="ew", pady=5)
        self.nav_manual = ttk.Button(lateral, text="Control Manual", command=self.mostrar_manual)
        self.nav_manual.grid(row=4, column=0, sticky="ew", pady=5)
        self.nav_posicion = ttk.Button(lateral, text="Modo Pos. Específica", command=self.mostrar_posicion)
        self.nav_posicion.grid(row=5, column=0, sticky="ew", pady=5)

        area = ttk.Frame(cuerpo, padding=(26, 22))
        area.grid(row=0, column=1, sticky="nsew")
        area.columnconfigure(0, weight=1)
        area.rowconfigure(1, weight=1)
        barra = ttk.Frame(area)
        barra.grid(row=0, column=0, sticky="ew", pady=(0, 18))
        barra.columnconfigure(0, weight=1)
        ttk.Label(barra, textvariable=self.estado, style="Muted.TLabel").grid(row=0, column=1, sticky="e")
        paginas = ttk.Frame(area)
        paginas.grid(row=1, column=0, sticky="nsew")
        paginas.columnconfigure(0, weight=1)
        paginas.rowconfigure(0, weight=1)
        self.vista_inicio, self.inicio = self.crear_pagina(paginas)
        self.vista_manual, self.manual = self.crear_pagina(paginas)
        self.vista_continuo, self.continuo = self.crear_pagina(paginas)
        self.vista_posicion, self.posicion = self.crear_pagina(paginas)
        self.crear_inicio()
        self.crear_manual()
        self.crear_continuo()
        self.crear_posicion()
        pie = ttk.Frame(area)
        pie.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        ttk.Checkbutton(pie, text="Registro de comunicación", variable=self.mostrar_registro, command=self.alternar_registro).pack(side="left")
        ttk.Label(pie, textvariable=self.datos, style="Muted.TLabel").pack(side="right")
        self.panel_registro = ttk.Frame(self.ventana, padding=(15, 5, 15, 12))
        self.panel_registro.grid(row=1, column=0, sticky="ew")
        self.registro = tk.Text(self.panel_registro, height=5, wrap="word", state="disabled", font=("Consolas", 9), bg="#0B131C", fg=SUAVE, relief="flat", padx=10, pady=8)
        self.registro.pack(fill="x")
        self.panel_registro.grid_remove()

    def crear_pagina(self, padre):
        contenedor = ttk.Frame(padre)
        contenedor.grid(row=0, column=0, sticky="nsew")
        contenedor.columnconfigure(0, weight=1)
        contenedor.rowconfigure(0, weight=1)
        lienzo = tk.Canvas(contenedor, bg=FONDO, highlightthickness=0)
        lienzo.grid(row=0, column=0, sticky="nsew")
        barra = ttk.Scrollbar(contenedor, orient="vertical", command=lienzo.yview)
        barra.grid(row=0, column=1, sticky="ns")
        lienzo.configure(yscrollcommand=barra.set)
        pagina = ttk.Frame(lienzo, padding=(0, 0, 8, 0))
        pagina.columnconfigure(0, weight=1)
        elemento = lienzo.create_window(0, 0, window=pagina, anchor="nw")
        pagina.bind("<Configure>", lambda evento: lienzo.configure(scrollregion=lienzo.bbox("all")))
        lienzo.bind("<Configure>", lambda evento: lienzo.itemconfigure(elemento, width=evento.width))
        return contenedor, pagina

    def crear_inicio(self):
        ttk.Label(self.inicio, text="Menú principal", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        conexion = ttk.Frame(self.inicio, style="Card.TFrame", padding=18)
        conexion.grid(row=2, column=0, sticky="ew")
        conexion.columnconfigure(0, weight=1)
        ttk.Label(conexion, text="Conexión", style="CardTitle.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(conexion, textvariable=self.resumen_conexion, style="CardMuted.TLabel").grid(row=1, column=0, columnspan=2, sticky="w", pady=(5, 12))
        acciones = ttk.Frame(conexion, style="Card.TFrame")
        acciones.grid(row=2, column=0, columnspan=2, sticky="w")
        self.selector = ttk.Combobox(acciones, textvariable=self.puerto, state="readonly", width=10)
        self.selector.pack(side="left", padx=(0, 8))
        self.actualizar = ttk.Button(acciones, text="Actualizar", command=self.actualizar_puertos)
        self.actualizar.pack(side="left", padx=(0, 8))
        self.boton_conectar = ttk.Button(acciones, text="Conectar", command=self.alternar_conexion, style="Accent.TButton")
        self.boton_conectar.pack(side="left", padx=(0, 8))
        self.boton_confirmar = ttk.Button(acciones, text="Confirmar modo PC", command=self.confirmar_conexion)
        self.boton_confirmar.pack(side="left")

        home = ttk.Frame(self.inicio, style="Card.TFrame", padding=18)
        home.grid(row=3, column=0, sticky="ew", pady=12)
        home.columnconfigure(0, weight=1)
        ttk.Label(home, text="HOME", style="CardTitle.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(home, textvariable=self.home_estado, style="CardMuted.TLabel").grid(row=0, column=1, sticky="e")

        ttk.Label(self.inicio, text="Modos de trabajo", font=("Segoe UI", 13, "bold")).grid(row=4, column=0, sticky="w", pady=(8, 10))
        modos = ttk.Frame(self.inicio)
        modos.grid(row=5, column=0, sticky="ew")
        for columna in range(3):
            modos.columnconfigure(columna, weight=1, uniform="modos")
        tarjetas = (
            ("Modo Continuo", "Recolección derecha e izquierda", "Entrar al modo"),
            ("Modo Pos. Especifica", "Agarre superior o lateral · Derecho o izquierdo", "Entrar al modo"),
            ("Control Manual", "Control por articulación", "Entrar al modo"),
        )
        for columna, (titulo, descripcion, boton) in enumerate(tarjetas):
            tarjeta = ttk.Frame(modos, style="Card.TFrame", padding=14)
            tarjeta.grid(row=0, column=columna, sticky="nsew", padx=(0, 10 if columna < 2 else 0))
            tarjeta.columnconfigure(0, weight=1)
            ttk.Label(tarjeta, text=titulo, style="CardTitle.TLabel", font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky="w")
            entrada = ttk.Button(tarjeta, text=boton, state="disabled")
            entrada.grid(row=2, column=0, sticky="ew")
            if columna == 0:
                entrada.configure(command=self.mostrar_continuo, style="Accent.TButton")
                self.entrar_continuo = entrada
            if columna == 1:
                entrada.configure(command=self.mostrar_posicion, style="Accent.TButton")
                self.entrar_posicion = entrada
            if columna == 2:
                entrada.configure(command=self.mostrar_manual, style="Accent.TButton")
                self.entrar_manual = entrada

    def crear_manual(self):
        cabecera = ttk.Frame(self.manual)
        cabecera.grid(row=0, column=0, sticky="ew")
        cabecera.columnconfigure(0, weight=1)
        ttk.Label(cabecera, text="Control Manual", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        self.boton_leer = ttk.Button(cabecera, text="Leer posiciones", command=lambda: self.consultar(13))
        self.boton_leer.grid(row=0, column=1, sticky="e")
        self.boton_home = ttk.Button(cabecera, text="Ir a Home", style="Accent.TButton", command=self.ir_home)
        self.boton_home.grid(row=0, column=2, sticky="e", padx=(10, 0))
        tabla = ttk.Frame(self.manual, style="Card.TFrame", padding=14)
        tabla.grid(row=2, column=0, sticky="ew")
        tabla.columnconfigure(1, weight=1, minsize=110)
        titulos = ("ACTUADOR", "MOVIMIENTO DIRECTO", "LEÍDO", "OBJETIVO", "TIEMPO / ms", "", "ENVIADO")
        for columna, texto in enumerate(titulos):
            ttk.Label(tabla, text=texto, style="CardMuted.TLabel", font=("Segoe UI", 8, "bold")).grid(row=0, column=columna, sticky="w", padx=(0, 9), pady=(0, 10))
        for identificador, (nombre, minimo, maximo) in ARTICULACIONES.items():
            descripcion = ttk.Frame(tabla, style="Card.TFrame")
            descripcion.grid(row=identificador, column=0, sticky="w", pady=8, padx=(0, 9))
            ttk.Label(descripcion, text=f"{identificador:02d}  {nombre}", style="CardTitle.TLabel", font=("Segoe UI", 10, "bold")).pack(anchor="w")
            ttk.Label(descripcion, text=f"Rango {minimo}–{maximo}", style="CardMuted.TLabel", font=("Segoe UI", 8)).pack(anchor="w")
            valor_barra = tk.DoubleVar(value=HOME[identificador])
            barra = ttk.Scale(tabla, from_=minimo, to=maximo, variable=valor_barra, orient="horizontal", command=lambda valor, id_servo=identificador: self.mover_barra(id_servo, valor))
            barra.grid(row=identificador, column=1, sticky="ew", padx=(0, 12))
            barra.bind("<ButtonRelease-1>", self.finalizar_arrastre)
            lectura = tk.StringVar(value="—")
            ttk.Label(tabla, textvariable=lectura, style="Accent.TLabel", font=("Segoe UI", 12, "bold")).grid(row=identificador, column=2, sticky="w", padx=(0, 10))
            objetivo = tk.StringVar(value="")
            entrada = ttk.Spinbox(tabla, from_=minimo, to=maximo, increment=10, textvariable=objetivo, width=6)
            entrada.grid(row=identificador, column=3, padx=(0, 9))
            duracion = tk.StringVar(value="1000")
            tiempo = ttk.Spinbox(tabla, from_=500, to=10000, increment=100, textvariable=duracion, width=7)
            tiempo.grid(row=identificador, column=4, padx=(0, 9))
            boton = ttk.Button(tabla, text="Mover", command=lambda id_servo=identificador: self.mover_articulacion(id_servo))
            boton.grid(row=identificador, column=5, padx=(0, 9))
            ultimo = tk.StringVar(value="—")
            ttk.Label(tabla, textvariable=ultimo, style="CardMuted.TLabel").grid(row=identificador, column=6, sticky="w")
            self.filas[identificador] = {"lectura": lectura, "objetivo": objetivo, "entrada": entrada, "barra": barra, "valor_barra": valor_barra, "duracion": duracion, "tiempo": tiempo, "boton": boton, "ultimo": ultimo}
        aplicar = ttk.Frame(self.manual, style="Card.TFrame", padding=14)
        aplicar.grid(row=3, column=0, sticky="ew", pady=(12, 0))
        aplicar.columnconfigure(0, weight=1)
        ttk.Label(aplicar, text="Posición conjunta", style="CardTitle.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(aplicar, text="Duración / ms", style="CardMuted.TLabel").grid(row=0, column=1, padx=(12, 10))
        self.tiempo_conjunto = ttk.Spinbox(aplicar, from_=500, to=10000, increment=100, textvariable=self.duracion_conjunta, width=8)
        self.tiempo_conjunto.grid(row=1, column=1, padx=(12, 10))
        self.boton_aplicar = ttk.Button(aplicar, text="Aplicar posiciones", style="Accent.TButton", command=self.aplicar_posiciones)
        self.boton_aplicar.grid(row=0, column=2, rowspan=2)
        ttk.Button(self.manual, text="Volver al menú", command=self.mostrar_inicio).grid(row=6, column=0, sticky="w")

    def crear_continuo(self):
        ttk.Label(self.continuo, text="Modo Continuo", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        panel = ttk.Frame(self.continuo, style="Card.TFrame", padding=16)
        panel.grid(row=2, column=0, sticky="ew")
        panel.columnconfigure(0, weight=1)
        ttk.Label(panel, text="Tipo de agarre", style="CardTitle.TLabel").grid(row=0,column=0,sticky="w")
        self.combo_continuo=ttk.Combobox(panel,textvariable=self.agarre_continuo,values=("Superior","Lateral"),state="readonly",width=18)
        self.combo_continuo.grid(row=1,column=0,sticky="w",pady=(6,10))
        ajustes=ttk.Frame(panel,style="Card.TFrame")
        ajustes.grid(row=3,column=0,sticky="ew",pady=12)
        self.controles_continuo=[]
        for col,(texto,var,lo,hi,inc) in enumerate((("Libre (ms)",self.duracion_libre,500,10000,500),
                ("Órdenes lineales",self.numero_lineal,3,30,1), ("Tiempo por orden (ms)",self.duracion_posicion,500,10000,250))):
            ttk.Label(ajustes,text=texto,style="CardMuted.TLabel").grid(row=0,column=col,sticky="w",padx=(0,12))
            w=ttk.Spinbox(ajustes,from_=lo,to=hi,increment=inc,textvariable=var,width=9)
            w.grid(row=1,column=col,sticky="w",padx=(0,12)); self.controles_continuo.append(w)
        ttk.Label(panel,textvariable=self.estado_secuencia,style="CardTitle.TLabel",wraplength=730).grid(row=4,column=0,sticky="w")
        ttk.Label(panel,textvariable=self.ciclos_estado,style="CardMuted.TLabel").grid(row=5,column=0,sticky="w",pady=(6,0))
        self.progreso_secuencia=ttk.Progressbar(panel,maximum=1,mode="determinate",style="Run.Horizontal.TProgressbar")
        self.progreso_secuencia.grid(row=7,column=0,sticky="ew",pady=12)
        botones=ttk.Frame(panel,style="Card.TFrame"); botones.grid(row=8,column=0,sticky="w")
        self.boton_iniciar=ttk.Button(botones,text="Iniciar continuo",style="Accent.TButton",command=self.iniciar_secuencia)
        self.boton_iniciar.pack(side="left",padx=(0,9))
        self.boton_pausa_continuo=ttk.Button(botones,text="Pausar",command=self.alternar_pausa)
        self.boton_pausa_continuo.pack(side="left",padx=(0,9))
        self.boton_detener=ttk.Button(botones,text="Detener e ir a HOME",command=self.detener_posicion)
        self.boton_detener.pack(side="left",padx=(0,9))
        aux=ttk.Frame(panel,style="Card.TFrame"); aux.grid(row=9,column=0,sticky="w",pady=(9,0))
        self.boton_leer_continuo=ttk.Button(aux,text="Leer posiciones",command=lambda:self.consultar(13))
        self.boton_leer_continuo.pack(side="left",padx=(0,9))
        self.boton_home_continuo=ttk.Button(aux,text="Ir a Home",command=self.ir_home)
        self.boton_home_continuo.pack(side="left")
        self.volver_continuo = ttk.Button(self.continuo,text="Volver al menú",command=self.mostrar_inicio)
        self.volver_continuo.grid(row=4,column=0,sticky="w",pady=(12,0))

    def crear_posicion(self):
        ttk.Label(self.posicion, text="Modo Posición Específica", style="Title.TLabel").grid(row=0, column=0, sticky="w")

        seleccion = ttk.Frame(self.posicion, style="Card.TFrame", padding=16)
        seleccion.grid(row=2, column=0, sticky="ew")
        seleccion.columnconfigure(0, weight=1)
        seleccion.columnconfigure(1, weight=1)
        ttk.Label(seleccion, text="Tipo de agarre", style="CardTitle.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(seleccion, text="Lado de recolección", style="CardTitle.TLabel").grid(row=0, column=1, sticky="w")
        self.combo_agarre = ttk.Combobox(seleccion, textvariable=self.agarre_posicion, values=("Superior", "Lateral"), state="readonly", width=18)
        self.combo_agarre.grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.combo_lado = ttk.Combobox(seleccion, textvariable=self.lado_posicion, values=("Derecho", "Izquierdo"), state="readonly", width=18)
        self.combo_lado.grid(row=1, column=1, sticky="w", pady=(8, 0))

        ejecucion = ttk.Frame(self.posicion, style="Card.TFrame", padding=16)
        ejecucion.grid(row=3, column=0, sticky="ew", pady=(12, 0))
        ejecucion.columnconfigure(0, weight=1)
        ttk.Label(ejecucion, textvariable=self.estado_posicion, style="CardTitle.TLabel").grid(row=0, column=0, columnspan=3, sticky="w")
        ajustes = ttk.Frame(ejecucion, style="Card.TFrame")
        ajustes.grid(row=1, column=0, columnspan=3, sticky="ew", pady=(10, 0))
        for col, (texto, variable, desde, hasta, incremento, atributo) in enumerate((
            ("Libre (ms)", self.duracion_libre, 500, 10000, 500, "tiempo_libre"),
            ("Órdenes lineales", self.numero_lineal, 3, 30, 1, "cantidad_lineal"),
            ("Tiempo por orden (ms)", self.duracion_posicion, 500, 10000, 250, "tiempo_posicion"))):
            ttk.Label(ajustes, text=texto, style="CardMuted.TLabel").grid(row=0,column=col,sticky="w",padx=(0,12))
            control=ttk.Spinbox(ajustes, from_=desde,to=hasta,increment=incremento,textvariable=variable,width=9)
            control.grid(row=1,column=col,sticky="w",padx=(0,12))
            setattr(self,atributo,control)
        self.progreso_posicion = ttk.Progressbar(ejecucion, maximum=1, mode="determinate", style="Run.Horizontal.TProgressbar")
        self.progreso_posicion.grid(row=2, column=0, columnspan=3, sticky="ew", pady=12)
        botones = ttk.Frame(ejecucion, style="Card.TFrame")
        botones.grid(row=3, column=0, columnspan=3, sticky="w")
        self.boton_iniciar_posicion = ttk.Button(botones, text="Iniciar recolección", style="Accent.TButton", command=self.iniciar_posicion)
        self.boton_iniciar_posicion.pack(side="left", padx=(0, 9))
        self.boton_pausa_posicion = ttk.Button(botones, text="Pausar", command=self.alternar_pausa)
        self.boton_pausa_posicion.pack(side="left", padx=(0, 9))
        self.boton_detener_posicion = ttk.Button(botones, text="Detener", command=self.detener_posicion)
        self.boton_detener_posicion.pack(side="left", padx=(0, 9))
        self.boton_leer_posicion = ttk.Button(botones, text="Leer posiciones", command=lambda: self.consultar(13))
        self.boton_leer_posicion.pack(side="left", padx=(0, 9))
        # Segunda fila para que los botones no queden fuera de la ventana.
        botones_auxiliares = ttk.Frame(ejecucion, style="Card.TFrame")
        botones_auxiliares.grid(row=4, column=0, columnspan=3, sticky="w", pady=(9, 0))
        self.boton_home_posicion = ttk.Button(botones_auxiliares, text="Ir a Home", style="Accent.TButton", command=self.ir_home)
        self.boton_home_posicion.pack(side="left", padx=(0, 9))
        self.volver_posicion = ttk.Button(self.posicion,text="Volver al menú",command=self.mostrar_inicio)
        self.volver_posicion.grid(row=5,column=0,sticky="w",pady=(12,0))

    def mostrar_posicion(self):
        if self.listo and self.conexion is not None and not self.secuencia_activa and not self.posicion_activa and not self.inicio_posicion_pendiente:
            self.finalizar_arrastre()
            self.vista_posicion.tkraise()

    def invalidar_plan(self, *_):
        if hasattr(self, 'info_plan'):
            self.info_plan.set('Trayectoria pendiente')
        if hasattr(self, 'info_continuo'):
            self.info_continuo.set('Trayectoria pendiente')

    def preparar_trayectoria_posicion(self, inicio=None):
        return planificar(self.agarre_posicion.get(), self.lado_posicion.get(),
                          int(self.numero_lineal.get()), int(self.duracion_posicion.get()),
                          int(self.duracion_libre.get()), inicio=inicio)

    def describir_plan(self, plan):
        comandos, etiquetas, avisos, error, suelo, caja = plan
        texto = (f'{len(comandos)} órdenes · {sum(t for _,t in comandos)/1000:.1f} s nominales · '
                 f'error rectilíneo estimado: {error:.2f} mm')
        distancia = f'{caja:.2f} mm' if math.isfinite(caja) else 'no evaluada (caja sin definir)'
        self.escribir(texto + f' | Z mínima={suelo:.2f} mm | distancia caja={distancia}')
        lineas = [texto, f'Distancia mínima modelada a caja: {distancia}; Z mínima: {suelo:.2f} mm.',
                  'No incluye volumen real, mangueras, objeto ni seguimiento físico.', '']
        for aviso in avisos:
            self.escribir('AVISO: '+aviso)
            lineas.append('AVISO: '+aviso)
        lineas += ['', 'Orden de valores: ID2 | ID3 | ID4 | ID5 | ID6', '']
        for i,((objetivos,ms),etiqueta) in enumerate(zip(comandos,etiquetas),1):
            linea = f'{i:02d} | {etiqueta} | {ms} ms | '+ ' | '.join(str(objetivos[k]) for k in IDS)
            lineas.append(linea)
            self.escribir(linea)
        return '\n'.join(lineas)

    def estado_ciclo(self, mensaje):
        variable = self.estado_secuencia if self.modo_ejecucion == "continuo" else self.estado_posicion
        variable.set(mensaje)

    def iniciar_posicion(self):
        self.solicitar_inicio("especifica")

    def iniciar_secuencia(self):
        self.solicitar_inicio("continuo")

    def solicitar_inicio(self, modo):
        if (self.posicion_activa or not self.listo or self.conexion is None or
                self.tipo_servo != 2 or self.en_vivo or self.consulta_pendiente is not None or
                self.movimiento_tarea is not None or self.inicio_posicion_pendiente):
            return
        self.modo_ejecucion = modo
        self.inicio_posicion_pendiente = True
        self.estado_ciclo("Leyendo posiciones · Comprobando HOME")
        self.escribir("Inicio: solicitando lectura nueva de ID2–ID6.")
        self.consultar(13)

    def iniciar_posicion_con_lectura(self):
        if not self.listo or self.conexion is None or self.posicion_activa:
            return
        try:
            if set(self.posiciones) != set(IDS) or self.instante_lectura is None or time.monotonic()-self.instante_lectura > 30:
                raise ValueError("Lectura no válida o vencida. Inicia nuevamente.")
            desvios = {i: abs(self.posiciones[i]-HOME[i]) for i in IDS}
            self.escribir("Comprobación HOME: " + str(desvios))
            if max(desvios.values()) > LIMITE_DESVIO_HOME:
                raise ValueError("Desviación grande de HOME. Pulsa Ir a Home antes de iniciar.")
            if max(desvios.values()) > AVISO_HOME:
                if not messagebox.askyesno("HOME: diferencia de posición", "Desviaciones: " + str(desvios) + "\n¿El brazo está en HOME y la zona despejada?", default="no", parent=self.ventana):
                    self.estado_ciclo("Inicio cancelado"); return
                if time.monotonic()-self.instante_lectura > 30:
                    raise ValueError("Lectura vencida. Inicia nuevamente.")
            continuo = self.modo_ejecucion == "continuo"
            agarre = self.agarre_continuo.get() if continuo else self.agarre_posicion.get()
            self.agarre_ciclo = agarre
            args = (int(self.numero_lineal.get()),int(self.duracion_posicion.get()),int(self.duracion_libre.get()))
            self.planes_ciclo = []
            errores = []
            if continuo:
                der, izq, repetir_der, regreso = planificar_continuo(agarre,*args,inicio=self.posiciones)
                planes = (der, izq, repetir_der)
                lados = ("Derecho", "Izquierdo", "Derecho")
                self.regreso_home = regreso
            else:
                lados = (self.lado_posicion.get(),)
                planes = (planificar(agarre,lados[0],*args,inicio=self.posiciones),)
            for lado,plan in zip(lados,planes):
                self.escribir(f"Plan · {lado}")
                self.describir_plan(plan)
                acciones_lado = acciones_ciclo(plan,lado)
                self.planes_ciclo.append(acciones_lado)
                self.escribir(f"Acomodo · {REPETICIONES_ACOMODO} repeticiones · {DURACION_ACOMODO_MS} ms por movimiento · ID4={ID4_ACOMODO} · ID2={ID2_ACOMODO_MIN}–{ID2_ACOMODO_MAX}. Verificar holguras físicas y manguera.")
                errores.append(plan[3])
            if continuo:
                # 0: primera derecha; 1: izquierda; 2: derecha repetida; 3: regreso.
                self.planes_ciclo.append([self.regreso_home])
            if time.monotonic()-self.instante_lectura > 30:
                raise ValueError("Lectura vencida durante el cálculo. Inicia nuevamente.")
        except (ValueError,TypeError,KeyError,OSError) as error:
            self.estado_ciclo(str(error)); self.escribir("Inicio rechazado: " + str(error)); return
        acciones = [a for lado in (self.planes_ciclo[1:3] if continuo else self.planes_ciclo) for a in lado]
        nominal = sum(a[1] for a in acciones)/1000
        total = sum(a[0] is not None for a in acciones)
        info = f"{total} órdenes · {nominal:.1f} s nominales (incluye esperas) · error estimado {max(errores):.2f} mm"
        (self.info_continuo if continuo else self.info_plan).set(info)
        self.posicion_activa = True
        self.posicion_detener = self.pausa_solicitada = self.pausado = False
        self.fase_orden = self.fin_espera = self.espera_restante = None
        self.lado_indice = self.ciclos_completados = 0
        self.reintentos_retorno = 0
        self.ciclos_estado.set("Ciclos completos: 0")
        self.posiciones = {}; self.instante_lectura = None
        self.cargar_lado()
        self.ejecutar_paso_posicion()

    def cargar_lado(self):
        self.trayectoria_posicion_preparada = self.planes_ciclo[self.lado_indice]
        self.indice_posicion = 0
        self.bomba_confirmada_indice = None
        progreso = self.progreso_secuencia if self.modo_ejecucion == "continuo" else self.progreso_posicion
        progreso.configure(maximum=len(self.trayectoria_posicion_preparada),value=0)

    def ejecutar_paso_posicion(self):
        self.tarea_posicion = None
        self.fase_orden = None
        self.fin_espera = None
        if not self.posicion_activa: return
        if self.conexion is None or not self.listo or self.tipo_servo != 2:
            self.finalizar_posicion("Conexión perdida · Ciclo cancelado", consultar=False); return
        if self.posicion_detener and self.modo_ejecucion != "continuo":
            self.finalizar_posicion("Detenido por el usuario"); return
        if self.pausa_solicitada:
            self.pausado = True
            self.estado_ciclo("Pausado · Reanudar conserva el paso")
            self.estado.set("Pausado")
            self.habilitar_controles(); return
        if self.indice_posicion >= len(self.trayectoria_posicion_preparada):
            if self.modo_ejecucion == "continuo" and self.lado_indice != 3:
                if self.lado_indice == 1:
                    self.ciclos_completados += 1
                    self.ciclos_estado.set(f"Ciclos completos: {self.ciclos_completados}")
                if self.posicion_detener:
                    # La recolección en curso termina en el predepósito.
                    # Leer antes de regresar; no ordenar HOME desde una pose baja.
                    self.reintentos_retorno = 0
                    self.consultar_retorno("lectura_predeposito"); return
                self.lado_indice = 2 if self.lado_indice == 1 else 1
                self.cargar_lado()
            else:
                self.reintentos_retorno = 0
                self.consultar_retorno("lectura_home"); return
        objetivos, duracion, etiqueta = self.trayectoria_posicion_preparada[self.indice_posicion]
        if self.modo_ejecucion == "continuo" and self.posicion_detener:
            self.estado_ciclo("Deteniendo · " + etiqueta)
            self.estado.set("Deteniendo" if self.lado_indice != 3 else "Regresando a HOME")
        else:
            self.estado_ciclo(etiqueta)
            self.estado.set("Modo continuo · En ejecución" if self.modo_ejecucion == "continuo" else "Posición específica · En ejecución")
        self.escribir(etiqueta)
        if " · Acomodo " in etiqueta and (self.bomba_activa or self.bomba_pedida is not None):
            self.finalizar_posicion("Acomodo cancelado: bomba no apagada", consultar=False)
            return
        if objetivos is None:
            # La espera comienza tras el ACK del GPIO; solo depósito exige lectura de llegada.
            if self.bomba_confirmada_indice == self.indice_posicion:
                self.programar_espera(duracion)
            else:
                self.intentos_lectura_bomba = 0
                self.intentos_mando_bomba = 0
                self.fase_orden = "estabilizacion_bomba"
                self.estado_ciclo(etiqueta + " · Estabilizando")
                # En recolección, una pieza alta puede limitar el recorrido real.
                # Enviar ON al terminar el tiempo del movimiento, sin exigir lectura.
                # En depósito se conserva la verificación antes de liberar el objeto.
                siguiente = (self.activar_bomba_recoleccion if " · Recolección · " in etiqueta
                             else self.consultar_llegada_bomba)
                self.tarea_posicion = self.ventana.after(ESTABILIZACION_BOMBA_MS, siguiente)
        else:
            if not self.transmitir_movimiento(objetivos, duracion):
                if self.posicion_activa: self.finalizar_posicion("Error de comunicación",consultar=False)
                return
            for i,v in objetivos.items(): self.filas[i]["objetivo"].set(str(v))
            self.indice_posicion += 1
            self.fase_orden = "movimiento"
            self.tarea_posicion = self.ventana.after(duracion + MARGEN_MOVIMIENTO_MS,self.ejecutar_paso_posicion)
        progreso = self.progreso_secuencia if self.modo_ejecucion == "continuo" else self.progreso_posicion
        progreso.configure(value=self.indice_posicion)
        self.habilitar_controles()

    def trama_bomba(self, orden):
        trama = bytes([0x55, 0x55, 3, CMD_BOMBA, orden])
        if self.conexion.write(trama) != len(trama):
            raise serial.SerialException("Envío incompleto de bomba")
        if orden != 2:
            self.escribir("TX · " + trama.hex(" ").upper())

    def cancelar_renovacion_bomba(self):
        if self.tarea_bomba is not None:
            self.ventana.after_cancel(self.tarea_bomba)
            self.tarea_bomba = None

    def renovar_bomba(self):
        self.tarea_bomba = None
        if not self.bomba_activa or self.conexion is None:
            return
        try:
            self.trama_bomba(2)
        except serial.SerialException as error:
            self.escribir("Error de renovación de bomba: " + str(error))
            self.desconectar()
            return
        self.tarea_bomba = self.ventana.after(BOMBA_RENOVACION_MS, self.renovar_bomba)

    def apagar_bomba_salida(self):
        # Intento de OFF incluso si se perdió un ACK de encendido.
        self.cancelar_renovacion_bomba()
        if self.conexion is not None:
            try:
                self.trama_bomba(0)
            except serial.SerialException as error:
                self.escribir("OFF no enviado: " + str(error) + ". Actúa el timeout del ESP32 si está operativo.")
        self.bomba_activa = False
        self.bomba_pedida = None

    def activar_bomba_recoleccion(self):
        self.tarea_posicion = None
        if not self.posicion_activa or self.conexion is None:
            return
        if self.posicion_detener and self.modo_ejecucion != "continuo":
            self.finalizar_posicion("Detenido antes del mando de bomba", consultar=False)
            return
        self.escribir("Bomba · Recolección: activación por tiempo, sin verificar posición articular")
        self.bomba_pedida = 1
        self.intentos_mando_bomba = 0
        self.enviar_mando_bomba()

    def consultar_llegada_bomba(self):
        self.tarea_posicion = None
        if not self.posicion_activa or self.conexion is None:
            return
        if self.posicion_detener and self.modo_ejecucion != "continuo":
            self.finalizar_posicion("Detenido antes del mando de bomba", consultar=False)
            return
        self.intentos_lectura_bomba += 1
        self.fase_orden = "lectura_bomba"
        intento = f"{self.intentos_lectura_bomba}/{INTENTOS_LECTURA_BOMBA}"
        self.estado_ciclo("Verificando llegada · " + intento)
        self.escribir("Bomba · Lectura de llegada " + intento)
        self.consultar(13, interno=True)

    def fallo_bomba(self, mensaje):
        # No avanzar ni mover a HOME desde una pose no confirmada.
        # Si se llegó a enviar ON, finalizar_posicion intenta enviar OFF.
        self.consulta_pendiente = None
        self.escribir("ERROR BOMBA · " + mensaje)
        self.finalizar_posicion(mensaje + " · Ciclo detenido", consultar=False)
        self.estado.set("Fallo de bomba/llegada")
        self.resumen_conexion.set(mensaje)

    def reintentar_lectura_bomba(self, motivo):
        self.consulta_pendiente = None
        self.escribir("Bomba · " + motivo)
        if self.intentos_lectura_bomba >= INTENTOS_LECTURA_BOMBA:
            self.fallo_bomba("Llegada no confirmada tras " + str(INTENTOS_LECTURA_BOMBA) + " lecturas: " + motivo)
            return
        self.fase_orden = "reintento_lectura_bomba"
        self.estado_ciclo("Reintentando lectura de llegada")
        self.tarea_posicion = self.ventana.after(REINTENTO_BOMBA_MS, self.consultar_llegada_bomba)

    def verificar_llegada_bomba(self):
        destino = self.trayectoria_posicion_preparada[self.indice_posicion-1][0]
        desvios = {i: abs(self.posiciones[i]-v) for i,v in destino.items()}
        desviacion = max(desvios.values())
        self.escribir("Bomba · Desviaciones: " + " | ".join(f"ID{i}={d}" for i,d in desvios.items()))
        if desviacion > TOLERANCIA_DEPOSITO_BOMBA:
            self.reintentar_lectura_bomba(f"Desviación máxima {desviacion} unidades; límite {TOLERANCIA_DEPOSITO_BOMBA}")
            return
        etiqueta = self.trayectoria_posicion_preparada[self.indice_posicion][2]
        self.bomba_pedida = int(" · Recolección · " in etiqueta)
        if self.bomba_pedida == 0:
            self.cancelar_renovacion_bomba()
        self.intentos_mando_bomba = 0
        self.enviar_mando_bomba()

    def enviar_mando_bomba(self):
        self.tarea_posicion = None
        if not self.posicion_activa or self.conexion is None:
            return
        if self.posicion_detener and self.modo_ejecucion != "continuo":
            self.finalizar_posicion("Detenido durante mando de bomba", consultar=False)
            return
        self.intentos_mando_bomba += 1
        self.fase_orden = "ack_bomba"
        self.consulta_pendiente = CMD_BOMBA
        self.respuesta.clear()
        orden = "ON" if self.bomba_pedida else "OFF"
        intento = f"{self.intentos_mando_bomba}/{INTENTOS_MANDO_BOMBA}"
        self.estado_ciclo(f"Confirmando bomba {orden} · {intento}")
        self.escribir(f"Bomba · Mando {orden} · intento {intento}")
        try:
            self.conexion.reset_input_buffer()
            self.trama_bomba(self.bomba_pedida)
        except serial.SerialException as error:
            # Un puerto perdido o una escritura parcial no equivalen a un ACK perdido.
            self.escribir("Error de mando de bomba: " + str(error))
            self.desconectar()
            return
        self.limite = time.monotonic() + TIMEOUT_BOMBA_S
        self.leer_respuesta()

    def reintentar_mando_bomba(self):
        self.consulta_pendiente = None
        orden = "ON" if self.bomba_pedida else "OFF"
        self.escribir(f"Bomba · Sin ACK válido de {orden}")
        if self.intentos_mando_bomba >= INTENTOS_MANDO_BOMBA:
            self.fallo_bomba(f"GPIO13 {orden} sin confirmación tras {INTENTOS_MANDO_BOMBA} intentos")
            return
        # ON y OFF son idempotentes en el firmware 3: repetir no invierte el estado.
        self.fase_orden = "reintento_ack_bomba"
        self.estado_ciclo(f"Reintentando bomba {orden}")
        self.tarea_posicion = self.ventana.after(REINTENTO_BOMBA_MS, self.enviar_mando_bomba)

    def programar_espera(self, ms):
        self.fase_orden = "espera"
        self.fin_espera = time.monotonic()+ms/1000
        self.tarea_posicion = self.ventana.after(ms,self.terminar_espera_objeto)

    def terminar_espera_objeto(self):
        self.tarea_posicion = None
        self.indice_posicion += 1
        self.espera_restante = None
        self.ejecutar_paso_posicion()

    def alternar_pausa(self):
        if not self.posicion_activa or self.posicion_detener: return
        if self.pausa_solicitada:
            self.pausa_solicitada = False
            if self.pausado:
                self.pausado = False
                if self.espera_restante is not None:
                    ms = self.espera_restante; self.espera_restante = None
                    self.estado_ciclo(self.trayectoria_posicion_preparada[self.indice_posicion][2] + " · Reanudada")
                    self.estado.set("En ejecución")
                    self.programar_espera(ms)
                else:
                    self.ejecutar_paso_posicion()
            else:
                self.estado_ciclo("Pausa cancelada · En ejecución")
        else:
            self.pausa_solicitada = True
            if self.fase_orden == "espera" and self.tarea_posicion is not None:
                self.espera_restante = max(0, math.ceil((self.fin_espera-time.monotonic())*1000))
                self.ventana.after_cancel(self.tarea_posicion); self.tarea_posicion = None
                self.pausado = True
                self.estado_ciclo(f"Pausado en espera · faltan {self.espera_restante/1000:.1f} s")
                self.estado.set("Pausado")
            else:
                self.estado_ciclo("Pausa solicitada · Finalizando la orden actual")
        self.habilitar_controles()

    def consultar_retorno(self, fase):
        self.tarea_posicion = None
        if not self.posicion_activa or self.conexion is None:
            return
        self.fase_orden = fase
        self.estado_ciclo("Comprobando HOME" if fase == "lectura_home" else "Comprobando predepósito")
        self.consultar(13, interno=True)

    def fallo_retorno(self, mensaje):
        continuo = self.modo_ejecucion == "continuo"
        self.finalizar_posicion(mensaje, consultar=False)
        self.escribir(mensaje)
        if continuo:
            self.resumen_conexion.set(mensaje)
            messagebox.showwarning("Retorno no confirmado", mensaje +
                "\nComprueba la posición real y las holguras antes de mover manualmente.", parent=self.ventana)

    def reintentar_retorno(self, fase, objetivos=None):
        # Reintentar la lectura si se perdió la respuesta; reenviar la pose
        # si el brazo quedó cerca del objetivo pero no llegó a la tolerancia.
        if self.reintentos_retorno >= REINTENTOS_RETORNO:
            return False
        self.reintentos_retorno += 1
        self.escribir(f"Retorno · reintento {self.reintentos_retorno}/{REINTENTOS_RETORNO} · {fase}")
        self.fase_orden = "reintento_retorno"
        demora = 250
        if objetivos is not None:
            if not self.transmitir_movimiento(objetivos, DURACION_HOME):
                return True  # transmitir_movimiento ya gestionó la desconexión
            for i,v in objetivos.items(): self.filas[i]["objetivo"].set(str(v))
            demora = DURACION_HOME + MARGEN_MOVIMIENTO_MS
        self.tarea_posicion = self.ventana.after(demora, lambda: self.consultar_retorno(fase))
        return True

    def verificar_predeposito(self):
        self.fase_orden = None
        pre, _ = puntos_deposito(self.agarre_ciclo)
        desvio = max(abs(self.posiciones[i]-v) for i,v in zip(IDS,pre))
        self.escribir(f"Predepósito · desviación máxima {desvio} unidades")
        if desvio > TOLERANCIA_RETORNO_HOME:
            if desvio <= LIMITE_DESVIO_HOME and self.reintentar_retorno("lectura_predeposito", dict(zip(IDS,pre))):
                return
            self.fallo_retorno(f"Predepósito fuera de tolerancia ({desvio}); HOME no enviado")
            return
        self.lado_indice = 3
        self.reintentos_retorno = 0
        self.cargar_lado()
        self.ejecutar_paso_posicion()

    def verificar_fin_lado(self):
        self.fase_orden = None
        desvio = max(abs(self.posiciones[i]-HOME[i]) for i in IDS)
        self.escribir(f"HOME final · desviación máxima {desvio} unidades")
        if desvio > TOLERANCIA_RETORNO_HOME:
            if desvio <= LIMITE_DESVIO_HOME and self.reintentar_retorno("lectura_home", HOME):
                return
            self.fallo_retorno(f"HOME final fuera de tolerancia ({desvio}); revisa la posición"); return
        if self.modo_ejecucion == "continuo":
            self.finalizar_posicion("Detenido · HOME confirmado",consultar=False)
            self.home_estado.set("HOME confirmado")
            self.resumen_conexion.set("Modo continuo detenido · HOME confirmado")
            # Mantener abierta la vista de modo continuo tras regresar al HOME físico.
            return
        if self.posicion_detener:
            self.finalizar_posicion("Detenido por el usuario",consultar=False); return
        self.ciclos_completados += 1
        self.ciclos_estado.set(f"Ciclos completos: {self.ciclos_completados}")
        self.finalizar_posicion("Ciclo completado · HOME confirmado",consultar=False)

    def detener_posicion(self):
        if not self.posicion_activa or self.posicion_detener: return
        self.posicion_detener = True
        if self.modo_ejecucion == "continuo":
            # Parada normal: finalizar el lado en curso y volver por predepósito.
            # Si estaba pausado, continuar solo ese lado, sin iniciar otro.
            self.pausa_solicitada = False
            estaba_pausado = self.pausado
            self.pausado = False
            self.estado_ciclo("Deteniendo · Finalizando recolección actual")
            self.estado.set("Deteniendo")
            self.habilitar_controles()
            if estaba_pausado:
                if self.espera_restante is not None:
                    ms = self.espera_restante
                    self.espera_restante = None
                    self.programar_espera(ms)
                else:
                    self.ejecutar_paso_posicion()
            return
        if self.pausado or self.fase_orden == "espera":
            self.finalizar_posicion("Detenido por el usuario")
        else:
            self.estado_ciclo("Deteniendo · Finalizando la orden actual")
            self.habilitar_controles()

    def finalizar_posicion(self, mensaje, consultar=True):
        if self.bomba_activa or self.bomba_pedida is not None:
            self.apagar_bomba_salida()
        self.posicion_activa = self.posicion_detener = self.pausado = self.pausa_solicitada = False
        self.fase_orden = self.fin_espera = self.espera_restante = None
        if self.tarea_posicion is not None:
            self.ventana.after_cancel(self.tarea_posicion); self.tarea_posicion = None
        self.estado_ciclo(mensaje)
        self.estado.set("Conectado · Listo" if self.conexion is not None else "Desconectado")
        self.habilitar_controles()
        if consultar and self.conexion is not None and self.listo: self.consultar(13)

    def mostrar_continuo(self):
        if self.listo and self.conexion is not None and not self.posicion_activa and not self.inicio_posicion_pendiente:
            self.finalizar_arrastre(); self.vista_continuo.tkraise()

    def sincronizar_barra(self, identificador, valor):
        _, minimo, maximo = ARTICULACIONES[identificador]
        self.actualizando_barras = True
        try:
            # La variable vinculada actualiza la vista sin generar una orden de movimiento.
            self.filas[identificador]["valor_barra"].set(max(minimo, min(maximo, valor)))
        finally:
            self.actualizando_barras = False

    def mover_barra(self, identificador, valor):
        if self.secuencia_activa or self.posicion_activa or self.actualizando_barras or identificador not in self.filas:
            return
        if not self.listo or self.conexion is None or self.tipo_servo != 2 or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            return
        if identificador not in self.posiciones:
            return
        _, minimo, maximo = ARTICULACIONES[identificador]
        objetivo = max(minimo, min(maximo, round(float(valor))))
        self.filas[identificador]["objetivo"].set(str(objetivo))
        self.objetivos_pendientes[identificador] = objetivo
        self.en_vivo = True
        if self.tarea_reposo is not None:
            self.ventana.after_cancel(self.tarea_reposo)
            self.tarea_reposo = None
        if self.tarea_envio is None:
            transcurrido = (time.monotonic() - self.ultimo_envio_barras) * 1000
            espera = max(0, round(INTERVALO_BARRAS_MS - transcurrido))
            self.tarea_envio = self.ventana.after(espera, self.enviar_barras)
        self.estado.set("Control directo activo")
        self.habilitar_controles()

    def enviar_barras(self):
        self.tarea_envio = None
        if not self.objetivos_pendientes:
            return
        if self.conexion is None or not self.listo or self.tipo_servo != 2 or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            self.cancelar_barras()
            self.habilitar_controles()
            return
        objetivos = self.objetivos_pendientes.copy()
        self.objetivos_pendientes.clear()
        if not self.transmitir_movimiento(objetivos, DURACION_BARRAS_MS):
            return
        self.ultimo_envio_barras = time.monotonic()
        if self.tarea_reposo is not None:
            self.ventana.after_cancel(self.tarea_reposo)
        self.tarea_reposo = self.ventana.after(LECTURA_TRAS_BARRAS_MS, self.leer_tras_barras)

    def finalizar_arrastre(self, evento=None):
        if self.tarea_envio is not None:
            self.ventana.after_cancel(self.tarea_envio)
            self.tarea_envio = None
        if self.objetivos_pendientes:
            self.enviar_barras()

    def leer_tras_barras(self):
        self.tarea_reposo = None
        if self.objetivos_pendientes or self.tarea_envio is not None:
            return
        self.en_vivo = False
        self.consultar(13)

    def cancelar_barras(self):
        for tarea in (self.tarea_envio, self.tarea_reposo):
            if tarea is not None:
                self.ventana.after_cancel(tarea)
        self.tarea_envio = None
        self.tarea_reposo = None
        self.objetivos_pendientes.clear()
        self.en_vivo = False

    def aplicar_posiciones(self):
        if self.secuencia_activa or self.posicion_activa or not self.listo or self.en_vivo or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            return
        try:
            objetivos = {identificador: int(fila["objetivo"].get()) for identificador, fila in self.filas.items()}
            duracion = int(self.duracion_conjunta.get())
        except ValueError:
            self.estado.set("Completa los cinco objetivos y la duración con números enteros")
            return
        self.enviar_movimientos(objetivos, duracion)

    def ir_home(self):
        if self.secuencia_activa or self.posicion_activa or not self.listo or self.en_vivo or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            return
        self.enviar_movimientos(HOME, DURACION_HOME, es_home=True)

    def mostrar_inicio(self):
        if self.posicion_activa or self.inicio_posicion_pendiente: return
        self.finalizar_arrastre()
        self.vista_inicio.tkraise()

    def mostrar_manual(self):
        if self.listo and not self.secuencia_activa and not self.posicion_activa:
            self.vista_manual.tkraise()

    def alternar_registro(self):
        if self.mostrar_registro.get():
            self.panel_registro.grid()
        else:
            self.panel_registro.grid_remove()

    def escribir(self, mensaje):
        self.registro.configure(state="normal")
        self.registro.insert("end", mensaje + "\n")
        self.registro.see("end")
        self.registro.configure(state="disabled")

    def actualizar_puertos(self):
        puertos = [puerto.device for puerto in list_ports.comports()]
        self.selector.configure(values=puertos)
        if self.puerto.get() not in puertos:
            self.puerto.set(puertos[0] if puertos else "")

    def alternar_conexion(self):
        if self.conexion is not None:
            self.desconectar()
            return
        if not self.puerto.get():
            self.resumen_conexion.set("Conecta el USB y pulsa Actualizar.")
            return
        conexion = serial.Serial(port=None, baudrate=9600, timeout=0, write_timeout=0.5)
        conexion.dtr = False
        conexion.rts = False
        conexion.port = self.puerto.get()
        try:
            conexion.open()
        except serial.SerialException as error:
            conexion.close()
            self.resumen_conexion.set("No se pudo abrir el puerto. Consulta el registro.")
            self.escribir(f"Error al abrir el puerto: {error}")
            return
        self.conexion = conexion
        self.fase_inicio = "firmware"
        self.estado.set("Esperando modo PC")
        self.resumen_conexion.set("KEY1: dos pitidos. Confirmar moverá el brazo a HOME.")
        self.boton_conectar.configure(text="Desconectar")
        self.selector.configure(state="disabled")
        self.actualizar.configure(state="disabled")
        self.escribir(f"{conexion.port} abierto a 9600 baudios, 8N1. Activa KEY1 antes de confirmar.")
        self.habilitar_controles()

    def confirmar_conexion(self):
        if self.fase_inicio == "firmware":
            self.consultar(1)
        elif self.fase_inicio in ("lectura_inicial", "lectura_home"):
            self.consultar(13)

    def consultar(self, comando=13, interno=False):
        if self.secuencia_activa or (self.posicion_activa and not interno) or self.conexion is None or self.en_vivo or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            return
        self.consulta_pendiente = comando
        self.posiciones = {}
        self.instante_lectura = None
        for fila in self.filas.values():
            fila["lectura"].set("…")
        self.habilitar_controles()
        self.respuesta.clear()
        trama = bytes([0x55, 0x55, 2, comando])
        try:
            self.conexion.reset_input_buffer()
            if self.conexion.write(trama) != len(trama):
                raise serial.SerialException("Envío incompleto")
        except serial.SerialException as error:
            self.escribir(f"Error de envío: {error}")
            self.desconectar()
            return
        self.escribir("TX · " + trama.hex(" ").upper())
        self.limite = time.monotonic() + 2
        self.leer_respuesta()

    def leer_respuesta(self):
        self.tarea = None
        try:
            self.respuesta.extend(self.conexion.read(256))
        except serial.SerialException as error:
            self.escribir(f"Error de lectura: {error}")
            self.desconectar()
            return
        while len(self.respuesta) >= 3:
            if self.respuesta[:2] != b"\x55\x55":
                del self.respuesta[0]
                continue
            longitud = self.respuesta[2]
            if longitud < 2 or longitud > 64:
                del self.respuesta[0]
                continue
            total = longitud + 2
            if len(self.respuesta) < total:
                break
            trama = bytes(self.respuesta[:total])
            del self.respuesta[:total]
            self.escribir("RX · " + trama.hex(" ").upper())
            if self.consulta_pendiente == 1 and trama[3] == 1 and len(trama) == 6:
                self.tipo_servo = trama[4]
                self.datos.set(f"{self.puerto.get()} · Tipo {trama[4]} · Firmware {trama[5]}")
                self.consulta_pendiente = None
                if self.tipo_servo != 2:
                    self.resumen_conexion.set("Se esperaba el robot de bus serial, tipo 2. Revisa la conexión y reintenta.")
                    self.habilitar_controles()
                    return
                if trama[5] != FIRMWARE_BOMBA:
                    self.resumen_conexion.set("Carga el firmware versión 3 con GPIO13 antes de iniciar.")
                    self.estado.set("Firmware incompatible")
                    self.habilitar_controles()
                    return
                self.fase_inicio = "lectura_inicial"
                self.estado.set("Preparando Home")
                self.consultar(13)
                return
            if self.consulta_pendiente == CMD_BOMBA and trama[3] == CMD_BOMBA and len(trama) == 5:
                if trama[4] != self.bomba_pedida:
                    self.escribir(f"Bomba · ACK inesperado {trama[4]}; esperando {self.bomba_pedida}")
                    continue
                self.consulta_pendiente = None
                self.bomba_activa = bool(trama[4])
                self.bomba_pedida = None
                self.cancelar_renovacion_bomba()
                if self.bomba_activa:
                    self.tarea_bomba = self.ventana.after(BOMBA_RENOVACION_MS, self.renovar_bomba)
                self.escribir("GPIO13 confirmado · " + ("ON" if self.bomba_activa else "OFF"))
                self.bomba_confirmada_indice = self.indice_posicion
                self.ejecutar_paso_posicion()
                return
            if self.consulta_pendiente == 13 and trama[3] == 13 and len(trama) == 19:
                posiciones = {
                    trama[i]: int.from_bytes(trama[i + 1:i + 3], "little")
                    for i in range(4, 19, 3)
                }
                if set(posiciones) != set(ARTICULACIONES) or any(not 0 <= valor <= 1000 for valor in posiciones.values()):
                    continue
                self.posiciones = posiciones
                # Registrar la hora de cada lectura válida, no la de la solicitud.
                self.instante_lectura = time.monotonic()
                self.consulta_pendiente = None
                self.actualizar_lecturas()
                self.escribir("Lectura · " + " | ".join(f"ID{identificador}={valor}" for identificador, valor in posiciones.items()))
                if self.fase_inicio == "lectura_inicial":
                    self.enviar_movimientos(HOME, DURACION_HOME, es_home=True)
                    return
                if self.fase_inicio == "lectura_home":
                    self.fase_inicio = "listo"
                    self.listo = True
                    self.home_estado.set("Home enviado · Lectura recibida")
                    self.resumen_conexion.set("Robot conectado. Selecciona un modo de trabajo.")
                    error_home = max(abs(posiciones[i] - HOME[i]) for i in IDS_TRAYECTORIA)
                    self.estado_posicion.set(
                        f"HOME leído · Desviación máxima: {error_home} unidades"
                        if error_home <= AVISO_HOME else
                        f"HOME enviado · Desviación máxima: {error_home} unidades; revisa la posición")
                if self.posicion_activa and self.fase_orden == "lectura_bomba":
                    if self.posicion_detener and self.modo_ejecucion != "continuo":
                        self.finalizar_posicion("Detenido antes del mando de bomba", consultar=False)
                    else:
                        self.verificar_llegada_bomba()
                    return
                if self.posicion_activa and self.fase_orden == "lectura_predeposito":
                    self.verificar_predeposito()
                    return
                if self.posicion_activa and self.fase_orden == "lectura_home":
                    self.verificar_fin_lado()
                    return
                if self.verificar_home_final:
                    self.verificar_home_final = False
                    desvio=max(abs(posiciones[i]-HOME[i]) for i in IDS)
                    mensaje=(f'Ciclo completado · HOME confirmado (error {desvio})' if desvio<=AVISO_HOME else
                             f'Ciclo enviado · HOME fuera de tolerancia (error {desvio})')
                    self.estado_posicion.set(mensaje)
                    self.escribir(mensaje)
                self.estado.set("Conectado · Listo")
                # Consumir la solicitud una sola vez, tras recibir los cinco IDs.
                iniciar = self.inicio_posicion_pendiente
                self.inicio_posicion_pendiente = False
                self.habilitar_controles()
                if iniciar:
                    self.iniciar_posicion_con_lectura()
                return
        if time.monotonic() >= self.limite:
            if self.posicion_activa and self.fase_orden == "lectura_bomba":
                self.reintentar_lectura_bomba("Sin lectura válida de los cinco servos")
                return
            if self.posicion_activa and self.fase_orden == "ack_bomba":
                self.reintentar_mando_bomba()
                return
            if self.posicion_activa and self.fase_orden in ("lectura_home", "lectura_predeposito"):
                fase = self.fase_orden
                punto = "HOME" if fase == "lectura_home" else "predepósito"
                self.consulta_pendiente = None; self.instante_lectura = None
                if self.reintentar_retorno(fase):
                    return
                self.fallo_retorno(f"Sin respuesta de {punto} · Retorno no confirmado")
                return
            if self.verificar_home_final:
                self.verificar_home_final=False
                self.estado_posicion.set("Ciclo enviado · sin confirmación de HOME final")
            self.consulta_pendiente = None
            self.instante_lectura = None
            if self.inicio_posicion_pendiente:
                self.inicio_posicion_pendiente = False
                self.estado_ciclo("Sin respuesta válida de los cinco servos. Reintenta el inicio.")
                self.escribir("Inicio cancelado: no se recibió una lectura válida.")
            self.estado.set("Sin respuesta válida")
            if self.listo:
                self.resumen_conexion.set("Consulta sin respuesta. En Control Manual, pulsa Leer posiciones.")
            else:
                self.resumen_conexion.set("Comprueba KEY1 y la alimentación. Pulsa Confirmar modo PC o Reintentar conexión.")
            self.escribir("Consulta agotada. Revisa KEY1, alimentación y que LeArm.exe esté cerrado.")
            self.habilitar_controles()
            return
        self.tarea = self.ventana.after(40, self.leer_respuesta)

    def actualizar_lecturas(self):
        for identificador, valor in self.posiciones.items():
            fila = self.filas[identificador]
            fila["lectura"].set(str(valor))
            self.sincronizar_barra(identificador, valor)
            if not fila["objetivo"].get():
                _, minimo, maximo = ARTICULACIONES[identificador]
                fila["objetivo"].set(str(max(minimo, min(maximo, valor))))

    def mover_articulacion(self, identificador):
        if self.secuencia_activa or self.posicion_activa or not self.listo or self.en_vivo or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            return
        fila = self.filas[identificador]
        try:
            objetivo = int(fila["objetivo"].get())
            duracion = int(fila["duracion"].get())
        except ValueError:
            self.estado.set("Introduce valores enteros")
            return
        self.enviar_movimientos({identificador: objetivo}, duracion)

    def enviar_movimientos(self, objetivos, duracion, es_home=False):
        if self.secuencia_activa or self.posicion_activa or self.conexion is None or self.en_vivo or self.tipo_servo != 2 or self.consulta_pendiente is not None or self.movimiento_tarea is not None:
            return
        if not 500 <= duracion <= 10000:
            self.estado.set("Duración permitida: 500–10000 ms")
            return
        for identificador, objetivo in objetivos.items():
            _, minimo, maximo = ARTICULACIONES[identificador]
            if identificador not in self.posiciones:
                self.estado.set("Lee las posiciones antes de mover")
                return
            if not minimo <= objetivo <= maximo:
                self.estado.set(f"ID{identificador}: objetivo permitido {minimo}–{maximo}")
                return
        if not self.transmitir_movimiento(objetivos, duracion):
            return
        if es_home:
            self.fase_inicio = "home"
            self.home_estado.set("Movimiento a Home · 3 segundos")
            self.resumen_conexion.set("Home enviado. Esperando el movimiento y la lectura posterior.")
            for identificador, objetivo in HOME.items():
                self.filas[identificador]["objetivo"].set(str(objetivo))
        self.estado.set("Moviendo a Home" if es_home else "Movimiento en curso")
        if es_home:
            self.estado_posicion.set("Moviendo a HOME · Esperando lectura")
        self.posiciones = {}
        self.instante_lectura = None
        for fila in self.filas.values():
            fila["lectura"].set("…")
        self.movimiento_tarea = self.ventana.after(duracion + 500, self.finalizar_espera)
        self.habilitar_controles()

    def transmitir_movimiento(self, objetivos, duracion):
        if not objetivos or not set(objetivos).issubset(ARTICULACIONES):
            self.escribir("Movimiento rechazado: ID inexistente")
            return False
        trama = bytes([0x55, 0x55, 3 * len(objetivos) + 5, 3, len(objetivos)]) + duracion.to_bytes(2, "little")
        for identificador, objetivo in objetivos.items():
            trama += bytes([identificador]) + objetivo.to_bytes(2, "little")
        try:
            if self.conexion.write(trama) != len(trama):
                raise serial.SerialException("Envío incompleto")
        except serial.SerialException as error:
            self.escribir(f"Error de movimiento: {error}")
            self.desconectar()
            return False
        self.escribir("TX · " + trama.hex(" ").upper())
        for identificador, objetivo in objetivos.items():
            self.escribir(f"ID{identificador}: objetivo={objetivo}, duración={duracion} ms")
            self.filas[identificador]["ultimo"].set(str(objetivo))
        return True

    def finalizar_espera(self):
        self.movimiento_tarea = None
        if self.fase_inicio == "home":
            self.fase_inicio = "lectura_home"
        self.consultar(13)

    def habilitar_controles(self):
        disponible = not self.secuencia_activa and not self.posicion_activa and self.conexion is not None and self.consulta_pendiente is None and self.movimiento_tarea is None
        preparando = self.fase_inicio in ("firmware", "lectura_inicial", "lectura_home")
        self.boton_confirmar.configure(state="normal" if disponible and preparando else "disabled", text="Confirmar modo PC" if self.fase_inicio == "firmware" else "Reintentar conexión")
        disponible_discreto = disponible and not self.en_vivo
        self.boton_leer.configure(state="normal" if disponible_discreto and self.listo else "disabled")
        estado_conjunto = "normal" if disponible_discreto and self.listo and self.tipo_servo == 2 and set(self.posiciones) == set(ARTICULACIONES) else "disabled"
        self.boton_aplicar.configure(state=estado_conjunto)
        self.boton_home.configure(state=estado_conjunto)
        self.boton_home_posicion.configure(state=estado_conjunto)
        self.tiempo_conjunto.configure(state=estado_conjunto)
        self.boton_home_continuo.configure(state=estado_conjunto)
        self.boton_leer_continuo.configure(state="normal" if disponible_discreto and self.listo else "disabled")
        # Iniciar solicita su propia lectura, incluso si no hay datos en caché.
        estado_posicion = "normal" if (disponible_discreto and self.listo
                                      and self.tipo_servo == 2
                                      and not self.inicio_posicion_pendiente) else "disabled"
        self.boton_iniciar_posicion.configure(state=estado_posicion)
        self.boton_iniciar.configure(state=estado_posicion)
        self.boton_leer_posicion.configure(state="normal" if disponible_discreto and self.listo else "disabled")
        libre_plan = (disponible_discreto and self.listo and self.tipo_servo == 2
                     and not self.inicio_posicion_pendiente)
        for control in (self.tiempo_posicion,self.tiempo_libre,self.cantidad_lineal,*self.controles_continuo):
            control.configure(state="normal" if libre_plan else "disabled")
        for combo in (self.combo_agarre,self.combo_lado,self.combo_continuo):
            combo.configure(state="readonly" if libre_plan else "disabled")
        activo = self.posicion_activa and not self.posicion_detener
        for modo, pausa, detener in (("especifica",self.boton_pausa_posicion,self.boton_detener_posicion),
                                    ("continuo",self.boton_pausa_continuo,self.boton_detener)):
            estado_boton="normal" if activo and self.modo_ejecucion==modo else "disabled"
            pausa.configure(state=estado_boton,text="Reanudar" if self.pausa_solicitada else "Pausar")
            detener.configure(state=estado_boton)
        navegacion = "disabled" if self.posicion_activa or self.inicio_posicion_pendiente else "normal"
        for boton in (self.nav_inicio, self.volver_continuo, self.volver_posicion):
            boton.configure(state=navegacion)
        acceso_posicion = "normal" if libre_plan else "disabled"
        self.entrar_posicion.configure(state=acceso_posicion)
        self.nav_posicion.configure(state=acceso_posicion)
        self.entrar_continuo.configure(state=acceso_posicion)
        self.nav_continuo.configure(state=acceso_posicion)

        acceso = acceso_posicion
        self.entrar_manual.configure(state=acceso)
        self.nav_manual.configure(state=acceso)
        for identificador, fila in self.filas.items():
            habilitado = disponible and self.listo and self.tipo_servo == 2 and identificador in self.posiciones
            estado = "normal" if habilitado else "disabled"
            fila["entrada"].configure(state=estado)
            fila["barra"].configure(state=estado)
            estado_discreto = "normal" if habilitado and not self.en_vivo else "disabled"
            fila["tiempo"].configure(state=estado_discreto)
            fila["boton"].configure(state=estado_discreto)

    def desconectar(self):
        self.apagar_bomba_salida()
        self.pausa_solicitada = self.pausado = False
        self.fase_orden = self.fin_espera = self.espera_restante = None
        self.planes_ciclo = []
        self.verificar_home_final = False
        if self.tarea_posicion is not None:
            self.ventana.after_cancel(self.tarea_posicion)
            self.tarea_posicion = None
        self.posicion_activa = False
        self.posicion_detener = False
        self.indice_posicion = 0
        self.progreso_posicion.configure(value=0)
        self.estado_posicion.set("Preparado para iniciar")
        if self.tarea_secuencia is not None:
            self.ventana.after_cancel(self.tarea_secuencia)
            self.tarea_secuencia = None
        self.secuencia_activa = False
        self.repetir_secuencia = False
        self.detener_solicitado = False
        self.indice_secuencia = 0
        self.ciclos_completados = 0
        self.ciclos_estado.set("Ciclos completos: 0")
        self.estado_secuencia.set("Preparado para iniciar")
        self.progreso_secuencia.configure(value=0)
        self.cancelar_barras()
        self.ultimo_envio_barras = 0.0
        for tarea in (self.tarea, self.movimiento_tarea):
            if tarea is not None:
                self.ventana.after_cancel(tarea)
        self.tarea = None
        self.movimiento_tarea = None
        self.consulta_pendiente = None
        self.fase_inicio = None
        self.tipo_servo = None
        self.listo = False
        self.posiciones = {}
        self.instante_lectura = None
        self.inicio_posicion_pendiente = False
        if self.conexion is not None:
            self.conexion.close()
            self.conexion = None
        for fila in self.filas.values():
            fila["lectura"].set("—")
            fila["objetivo"].set("")
            fila["ultimo"].set("—")
        self.estado.set("Desconectado")
        self.resumen_conexion.set("Conecta el robot para comenzar")
        self.home_estado.set("Pendiente de conexión")
        self.datos.set("USB serial · 9600 baudios")
        self.boton_conectar.configure(text="Conectar")
        self.selector.configure(state="readonly")
        self.actualizar.configure(state="normal")
        self.habilitar_controles()
        self.mostrar_inicio()
        self.escribir("Puerto cerrado. Un movimiento ya enviado puede continuar en el robot.")

    def cerrar(self):
        self.desconectar()
        self.ventana.destroy()


if __name__ == "__main__":
    if '--validar' in sys.argv:
        for clave in PUNTOS:
            plan=planificar(*clave)
            acciones=acciones_ciclo(plan,clave[1])
            print(clave, len(plan[0]), 'ordenes;', sum(ms for _,ms,_ in acciones)/1000,
                  's incluidas esperas; error rectilineo', round(plan[3],3), 'mm')
            for aviso in plan[2]: print('  AVISO:',aviso)
        for agarre in ('Superior','Lateral'):
            der, izq, repetir_der, regreso = planificar_continuo(agarre)
            acciones = acciones_ciclo(repetir_der,'Derecho') + acciones_ciclo(izq,'Izquierdo')
            print('Continuo',agarre,sum(obj is not None for obj,_,_ in acciones),
                  'ordenes por pareja repetida;',sum(ms for _,ms,_ in acciones)/1000,'s incluidas esperas; retorno HOME separado')
            for aviso in dict.fromkeys(der[2]+izq[2]+repetir_der[2]): print('  AVISO:',aviso)
    else:
        import serial
        from serial.tools import list_ports
        raiz = tk.Tk()
        InterfazLeArm(raiz)
        raiz.mainloop()
