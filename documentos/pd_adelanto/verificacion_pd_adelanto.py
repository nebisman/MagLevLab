#!/usr/bin/env python3
"""
Verificacion numerica de la equivalencia PD con filtro <-> compensador de adelanto.

    PD:       C(s)  = kp + kd*s / ((kd/N)*s + 1)
    Adelanto: C'(s) = k * (a*T*s + 1) / (T*s + 1)

Genera, en la carpeta de este script:
    valores.tex      macros LaTeX con todos los numeros que usa el documento
    bode_ejA.dat     respuesta en frecuencia del ejemplo A (para pgfplots)
    bode_ejB.dat     respuesta en frecuencia del ejemplo B (para pgfplots)
    bode_discreto.dat respuesta en frecuencia continua, Tustin y Euler hacia atras
                     del controlador del firmware (seccion 3)

Uso:  python3 verificacion_pd_adelanto.py
"""

from pathlib import Path

import numpy as np
from scipy.optimize import brentq
from scipy.signal import cont2discrete, lfilter

AQUI = Path(__file__).resolve().parent


# ---------------------------------------------------------------------------
# Seccion 1: conversion entre las dos formas
# ---------------------------------------------------------------------------

def pd_desde_adelanto(k, a, T):
    """(k, a, T) -> (kp, kd, N)."""
    return k, k * T * (a - 1.0), k * (a - 1.0)


def adelanto_desde_pd(kp, kd, N):
    """(kp, kd, N) -> (k, a, T)."""
    return kp, 1.0 + N / kp, kd / N


def C_adelanto(s, k, a, T):
    return k * (a * T * s + 1.0) / (T * s + 1.0)


def C_pd(s, kp, kd, N):
    return kp + kd * s / ((kd / N) * s + 1.0)


def polinomios_pd(kp, kd, N):
    """Numerador y denominador de C(s) en potencias decrecientes de s."""
    Tf = kd / N
    return np.array([kp * Tf + kd, kp]), np.array([Tf, 1.0])


# ---------------------------------------------------------------------------
# Seccion 2: diseno a partir de (phi_m, w_gc)
# ---------------------------------------------------------------------------

def evaluar(num, den, w):
    s = 1j * np.asarray(w, dtype=float)
    return np.polyval(num, s) / np.polyval(den, s)


def fase_desenrollada(num, den, w_final, w_min=1e-4, puntos=20000):
    """Fase continua (grados) de num/den en w_final, integrada desde w_min.

    Convencion: si la fase en w_min es positiva se le resta 360 grados, de modo
    que una planta con fase -180 a baja frecuencia (p. ej. K/(s^2-p^2)) quede
    en -180 y no en +180.
    """
    w = np.logspace(np.log10(w_min), np.log10(w_final), puntos)
    fase = np.degrees(np.unwrap(np.angle(evaluar(num, den, w))))
    if fase[0] > 0:
        fase -= 360.0
    return fase[-1]


def disenar_pasos(numG, denG, phi_m_deg, wgc):
    """Secuencia de pasos clasica (maximo de fase en w_gc)."""
    G = evaluar(numG, denG, wgc)
    M = 1.0 / abs(G)
    angG = fase_desenrollada(numG, denG, wgc)
    phic = phi_m_deg - 180.0 - angG                  # fase que debe aportar C
    sphi = np.sin(np.radians(phic))
    a = (1.0 + sphi) / (1.0 - sphi)
    T = 1.0 / (wgc * np.sqrt(a))
    k = M / np.sqrt(a)
    kp, kd, N = pd_desde_adelanto(k, a, T)
    return dict(M=M, angG=angG, phic=phic, a=a, T=T, k=k, kp=kp, kd=kd, N=N)


def disenar_cerrado(M, phic_deg, wgc):
    """Formulas cerradas para (kp, kd, N)."""
    p = np.radians(phic_deg)
    kp = M * (1.0 - np.sin(p)) / np.cos(p)
    kd = 2.0 * M * np.sin(p) / (wgc * (1.0 + np.sin(p)))
    N = 2.0 * M * np.tan(p)
    return kp, kd, N


def disenar_familia(M, phic_deg, wgc, x):
    """Familia de soluciones parametrizada por x = T*w_gc, 0 < x < cot(phic)."""
    p = np.radians(phic_deg)
    kp = M * (np.cos(p) - x * np.sin(p))
    N = M * np.sin(p) * (1.0 + x**2) / x
    kd = M * np.sin(p) * (1.0 + x**2) / wgc
    return kp, kd, N


def verificar(numG, denG, kp, kd, N, w_min=1e-4, w_max=1e6):
    """Cruces de ganancia, margen de fase y polos de lazo cerrado."""
    numC, denC = polinomios_pd(kp, kd, N)
    numL, denL = np.polymul(numC, numG), np.polymul(denC, denG)

    def logmag(w):
        return np.log(abs(evaluar(numL, denL, w)))

    w = np.logspace(np.log10(w_min), np.log10(w_max), 200001)
    lm = np.log(np.abs(evaluar(numL, denL, w)))
    idx = np.where(np.sign(lm[:-1]) != np.sign(lm[1:]))[0]
    cruces = [brentq(logmag, w[i], w[i + 1], xtol=1e-14) for i in idx]
    margenes = [180.0 + fase_desenrollada(numL, denL, wc, w_min) for wc in cruces]
    polos = np.roots(np.polyadd(np.polymul(denC, denG), np.polymul(numC, numG)))
    return dict(cruces=cruces, margenes=margenes, polos=polos,
                numL=numL, denL=denL)


# ---------------------------------------------------------------------------
# Seccion 3: representacion de estado discreta con la transformacion bilineal
# ---------------------------------------------------------------------------

def tustin_ss(k, a, T, h, c=None):
    """Adelanto k(aTs+1)/(Ts+1) discretizado con s = c (z-1)/(z+1).

    c = 2/h es la transformacion bilineal (Tustin); c = w0/tan(w0*h/2) es la misma
    con predistorsion en w0. Realizacion con Bd = 1 - Ad: el estado es la entrada y
    filtrada, con ganancia unitaria en continua.
        x[n+1] = Ad x[n] + Bd y[n]
        w[n]   = Cd x[n] + Dd y[n]     (salida del controlador)
    """
    if c is None:
        c = 2.0 / h
    Tc = T * c
    Ad = (Tc - 1.0) / (Tc + 1.0)
    Bd = 2.0 / (Tc + 1.0)
    Cd = -k * Tc * (a - 1.0) / (Tc + 1.0)
    Dd = k * (a * Tc + 1.0) / (Tc + 1.0)
    return Ad, Bd, Cd, Dd


def Cz_ss(ss, zz):
    """Funcion de transferencia de la realizacion evaluada en zz."""
    Ad, Bd, Cd, Dd = ss
    return Dd + Cd * Bd / (zz - Ad)


def simular_ss(ss, y, x0=0.0):
    """Recursion en espacio de estados; devuelve la salida del controlador w[n]."""
    Ad, Bd, Cd, Dd = ss
    x, w_sal = x0, np.empty_like(y)
    for n, yn in enumerate(y):
        w_sal[n] = Cd * x + Dd * yn
        x = Ad * x + Bd * yn
    return w_sal


def euler_atras_pd(kp, kd, N, h):
    """Discretizacion que usa hoy el firmware: kp*y + D, con D por Euler hacia atras."""
    Tf = kd / N
    ad, bd = Tf / (Tf + h), kd / (Tf + h)
    return lambda zz: kp + bd * (1.0 - 1.0 / zz) / (1.0 - ad / zz)


# ---------------------------------------------------------------------------
# Utilidades de salida
# ---------------------------------------------------------------------------

def f(x, cifras=5):
    """Numero en notacion decimal con 'cifras' cifras significativas."""
    texto = np.format_float_positional(float(x), precision=cifras, unique=False,
                                       fractional=False, trim='k')
    return texto.rstrip('.')


def cientifico(x, cifras=2):
    """Numero en notacion cientifica para LaTeX, p. ej. 1.5\\times10^{-14}."""
    mant, exp = f"{x:.{cifras - 1}e}".split("e")
    return f"{mant}\\times10^{{{int(exp)}}}"


def polos_latex(polos, cifras=4):
    """Lista de polos en LaTeX, agrupando pares complejos conjugados."""
    partes, usados = [], set()
    orden = sorted(range(len(polos)), key=lambda i: (polos[i].real, -polos[i].imag))
    for i in orden:
        if i in usados:
            continue
        p = polos[i]
        if abs(p.imag) < 1e-9 * max(1.0, abs(p)):
            partes.append(f"{f(p.real, cifras)}")
        else:
            usados.update(j for j in orden
                          if j != i and abs(polos[j] - np.conj(p)) < 1e-6 * abs(p))
            partes.append(f"{f(p.real, cifras)} \\pm {f(abs(p.imag), cifras)}\\,j")
        usados.add(i)
    return ",\\; ".join(partes)


def escribir_bode(ruta, numG, denG, numL, denL, w):
    G, L = evaluar(numG, denG, w), evaluar(numL, denL, w)
    fG = np.degrees(np.unwrap(np.angle(G)))
    fL = np.degrees(np.unwrap(np.angle(L)))
    fG -= 360.0 * (fG[0] > 0)
    fL -= 360.0 * (fL[0] > 0)
    with open(ruta, "w") as fh:
        fh.write("w magG phaseG magL phaseL\n")
        for row in zip(w, 20 * np.log10(abs(G)), fG, 20 * np.log10(abs(L)), fL):
            fh.write(" ".join(f"{v:.6g}" for v in row) + "\n")


# ---------------------------------------------------------------------------
# Programa principal
# ---------------------------------------------------------------------------

def main():
    macros = {}
    print("=" * 72)
    print("Seccion 1: k = 1, T = 1")
    print("=" * 72)
    s_prueba = 1j * np.logspace(-3, 3, 2001)
    letras = {2: "Dos", 5: "Cinco", 10: "Diez"}
    for a in (2, 5, 10):
        kp, kd, N = pd_desde_adelanto(1.0, a, 1.0)
        k2, a2, T2 = adelanto_desde_pd(kp, kd, N)
        err = np.max(np.abs(C_pd(s_prueba, kp, kd, N) - C_adelanto(s_prueba, 1, a, 1))
                     / np.abs(C_adelanto(s_prueba, 1, a, 1)))
        phimax = np.degrees(np.arcsin((a - 1) / (a + 1)))
        wmax = 1 / np.sqrt(a)
        print(f"a={a:2d}: kp={kp:g} kd={kd:g} N={N:g} | ida y vuelta: k={k2:g} a={a2:g} "
              f"T={T2:g} | error rel. max={err:.1e} | phimax={phimax:.4f} wmax={wmax:.5f}")
        L = letras[a]
        macros.update({f"TabPhimax{L}": f(phimax, 4), f"TabWmax{L}": f(wmax, 4),
                       f"TabCmax{L}": f(np.sqrt(a), 4)})
        assert err < 1e-12

    # ------------------------------------------------------------------ Ej. A
    phi_m = 45.0
    disenos = {}
    ejemplos = {
        # nombre: (numG, denG, w_gc, rejilla de Bode)
        "A": (np.array([1.0]), np.array([1.0, 1.0, 0.0]), 5.0, np.logspace(-2, 3, 500)),
        "B": (np.array([1000.0]), np.array([1.0, 0.0, -20.0**2]), 40.0,
              np.logspace(0, 4, 500)),
    }
    for nombre, (numG, denG, wgc, wbode) in ejemplos.items():
        print("=" * 72)
        print(f"Ejemplo {nombre}: G = {numG} / {denG}, phi_m = {phi_m}, w_gc = {wgc}")
        print("=" * 72)
        d = disenar_pasos(numG, denG, phi_m, wgc)
        disenos[nombre] = d
        kp_c, kd_c, N_c = disenar_cerrado(d["M"], d["phic"], wgc)
        for clave in ("M", "angG", "phic", "a", "T", "k", "kp", "kd", "N"):
            print(f"  {clave:5s} = {d[clave]:.10g}")
        print(f"  formulas cerradas: kp={kp_c:.10g} kd={kd_c:.10g} N={N_c:.10g}")
        assert np.allclose([kp_c, kd_c, N_c], [d["kp"], d["kd"], d["N"]], rtol=1e-12)

        # C(j w_gc) debe ser M e^{j phic}
        Cw = C_pd(1j * wgc, d["kp"], d["kd"], d["N"])
        print(f"  |C(jwgc)| = {abs(Cw):.10g} (M = {d['M']:.10g}), "
              f"angC(jwgc) = {np.degrees(np.angle(Cw)):.10g} (phic = {d['phic']:.10g})")
        # PD y adelanto tienen la misma respuesta en frecuencia
        err = np.max(np.abs(C_pd(s_prueba * wgc, d["kp"], d["kd"], d["N"])
                            - C_adelanto(s_prueba * wgc, d["k"], d["a"], d["T"])))
        print(f"  max |C_PD - C_adelanto| en la rejilla = {err:.2e}")

        v = verificar(numG, denG, d["kp"], d["kd"], d["N"])
        print(f"  cruces de ganancia: {v['cruces']}")
        print(f"  margenes de fase:   {v['margenes']}")
        print(f"  polos lazo cerrado: {v['polos']}")
        assert len(v["cruces"]) == 1
        assert abs(v["cruces"][0] - wgc) < 1e-9 * wgc
        assert abs(v["margenes"][0] - phi_m) < 1e-6
        assert np.all(v["polos"].real < 0)

        # La familia general recupera el diseno canonico con x* = cos/(1+sin)
        p = np.radians(d["phic"])
        xstar = np.cos(p) / (1 + np.sin(p))
        assert np.allclose(disenar_familia(d["M"], d["phic"], wgc, xstar),
                           (d["kp"], d["kd"], d["N"]), rtol=1e-12)
        # ... y cualquier otro x en (0, cot(phic)) tambien cumple la especificacion
        for x in np.linspace(0.05, 0.95, 7) / np.tan(p):
            kp_x, kd_x, N_x = disenar_familia(d["M"], d["phic"], wgc, x)
            Cx = C_pd(1j * wgc, kp_x, kd_x, N_x)
            assert abs(abs(Cx) - d["M"]) < 1e-9 * d["M"]
            assert abs(np.degrees(np.angle(Cx)) - d["phic"]) < 1e-9

        E = f"Ej{nombre}"
        macros.update({
            f"{E}M": f(d["M"]), f"{E}AbsG": f(1 / d["M"]), f"{E}AngG": f(d["angG"]),
            f"{E}Phic": f(d["phic"]), f"{E}SinPhic": f(np.sin(p)),
            f"{E}A": f(d["a"]), f"{E}SqrtA": f(np.sqrt(d["a"])),
            f"{E}T": f(d["T"]), f"{E}K": f(d["k"]), f"{E}aT": f(d["a"] * d["T"]),
            f"{E}Err": cientifico(err),
            f"{E}Kp": f(d["kp"]), f"{E}Kd": f(d["kd"]), f"{E}N": f(d["N"]),
            f"{E}Wz": f(1 / (d["a"] * d["T"])), f"{E}Wp": f(1 / d["T"]),
            f"{E}KpMasN": f(d["kp"] + d["N"]),
            f"{E}Wc": f(v["cruces"][0], 7), f"{E}PM": f(v["margenes"][0], 7),
            f"{E}AbsC": f(abs(Cw)), f"{E}AngC": f(np.degrees(np.angle(Cw))),
            f"{E}Polos": polos_latex(v["polos"]),
        })
        escribir_bode(AQUI / f"bode_ej{nombre}.dat", numG, denG, v["numL"], v["denL"], wbode)

        if nombre == "B":
            K, p2 = numG[0], -denG[2]
            # condicion de estabilidad kK > p^2 (ver documento)
            print(f"  k*K = {d['k'] * K:.6g} > p^2 = {p2:.6g}")
            assert d["k"] * K > p2
            # polinomio caracteristico en forma monica
            numC, denC = polinomios_pd(d["kp"], d["kd"], d["N"])
            car = np.polyadd(np.polymul(denC, denG), np.polymul(numC, numG))
            car = car / car[0]
            macros.update({f"{E}CarDos": f(car[1]), f"{E}CarUno": f(car[2]),
                           f"{E}CarCero": f(car[3]),
                           f"{E}KK": f(d["k"] * K), f"{E}Ptwo": f(p2),
                           # la ganancia de lazo puede bajar hasta p^2/(kK) (ver documento)
                           f"{E}BetaMin": f(p2 / (d["k"] * K), 4),
                           f"{E}GmInfdB": f(20 * np.log10(p2 / (d["k"] * K)), 3),
                           # estabilidad del diseno canonico: w_gc > p*sqrt(sqrt(a)-1)
                           f"{E}WgcMin": f(np.sqrt(p2 * (np.sqrt(d["a"]) - 1)), 4)})

    # ------------------------------------------------------------- Seccion 3
    print("=" * 72)
    print("Seccion 3: representacion de estado discreta (transformacion bilineal)")
    print("=" * 72)
    h = 0.002
    # valores por defecto de adelanto_control_maglev.ino: k = 1, phi_m = 50, frec_cruce_wg = 53
    fw_phi, fw_wgc, fw_kp = 50.0, 53.0, 1.0
    # punto de operacion del comentario del firmware: p = sqrt(2g/x0) con x0 = 20 mm
    fw_g, fw_x0 = 9.81, 0.020
    sfw = np.sin(np.radians(fw_phi))
    a_fw = (1 + sfw) / (1 - sfw)
    T_fw = 1 / (fw_wgc * np.sqrt(a_fw))
    casos = {
        # clave: (k, a, T, w_gc)
        "Fw": (fw_kp, a_fw, T_fw, fw_wgc),
        "EjA": (disenos["A"]["k"], disenos["A"]["a"], disenos["A"]["T"], 5.0),
        "EjB": (disenos["B"]["k"], disenos["B"]["a"], disenos["B"]["T"], 40.0),
    }
    y_prueba = np.random.default_rng(1).standard_normal(5000)
    for clave, (k, a, T, wgc) in casos.items():
        ss = tustin_ss(k, a, T, h)
        Ad, Bd, Cd, Dd = ss
        kp_, kd_, N_ = pd_desde_adelanto(k, a, T)
        gamma = 2 * kd_ / (2 * T + h)
        # forma PD de la realizacion: Cd = -gamma, Dd = kp + gamma, Ad = (2T-h)/(2T+h)
        assert np.allclose([Cd, Dd, Ad, Bd], [-gamma, kp_ + gamma, (2*T - h)/(2*T + h),
                                              2*h/(2*T + h)], rtol=1e-12)

        # 1) misma funcion de transferencia que scipy con el metodo bilineal
        numd, dend, _ = cont2discrete(([k * a * T, k], [T, 1.0]), h, method="bilinear")
        numd, dend = np.ravel(numd) / dend[0], np.ravel(dend) / dend[0]
        num_ss = np.array([Dd, Cd * Bd - Dd * Ad])      # (Dd z + CdBd - Dd Ad)/(z - Ad)
        den_ss = np.array([1.0, -Ad])
        err_tf = max(np.max(np.abs(num_ss - numd) / np.abs(numd)),
                     np.max(np.abs(den_ss - dend)))
        # 2) la recursion en espacio de estados coincide con filtrar con esa funcion
        w_ss = simular_ss(ss, y_prueba)
        err_sim = np.max(np.abs(w_ss - lfilter(num_ss, den_ss, y_prueba))) / np.max(np.abs(w_ss))
        # 3) ganancia en continua (z = 1) y en Nyquist (z = -1)
        c1, cm1 = Cz_ss(ss, 1.0), Cz_ss(ss, -1.0)
        # 4) respuesta en w_gc: continua, Tustin, Tustin predistorsionada, Euler hacia atras
        zg = np.exp(1j * wgc * h)
        Cc = C_adelanto(1j * wgc, k, a, T)
        Ct = Cz_ss(ss, zg)
        Cp = Cz_ss(tustin_ss(k, a, T, h, c=wgc / np.tan(wgc * h / 2)), zg)
        Ce = euler_atras_pd(kp_, kd_, N_, h)(zg)
        fases = [np.degrees(np.angle(v)) for v in (Cc, Ct, Cp, Ce)]
        cero_z = (2 * a * T - h) / (2 * a * T + h)

        print(f"{clave}: k={k:.6g} a={a:.6g} T={T:.6g} | Ad={Ad:.8g} Bd={Bd:.8g} "
              f"Cd={Cd:.8g} Dd={Dd:.8g}")
        print(f"     error FT vs scipy={err_tf:.1e}  error simulacion={err_sim:.1e}  "
              f"C(1)={c1:.8g} (k={k:.8g})  C(-1)={cm1:.8g} (ka={k*a:.8g})")
        print(f"     fase en wgc: continua={fases[0]:.4f} Tustin={fases[1]:.4f} "
              f"predistorsion={fases[2]:.4f} Euler atras={fases[3]:.4f}")
        assert err_tf < 1e-10 and err_sim < 1e-10
        assert abs(c1 - k) < 1e-12 * k and abs(cm1 - k * a) < 1e-9 * k * a
        assert abs(Cp - Cc) < 1e-9 * abs(Cc)
        assert 0 < Ad < 1

        macros.update({
            f"{clave}Ad": f(Ad, 6), f"{clave}Bd": f(Bd, 6),
            f"{clave}Cd": f(Cd, 6), f"{clave}Dd": f(Dd, 6),
            f"{clave}FaseT": f(fases[1], 5), f"{clave}FaseE": f(fases[3], 4),
            f"{clave}DifT": cientifico(abs(fases[1] - fases[0])),
            f"{clave}Zoh": f(np.degrees(wgc * h / 2), 3),
            f"{clave}PerdE": f(fases[0] - fases[3], 2),
        })
        if clave == "Fw":
            macros.update({
                "FwPhi": f"{fw_phi:g}", "FwWgc": f"{fw_wgc:g}", "FwKp": f"{fw_kp:g}",
                "FwA": f(a, 5), "FwT": f(T, 5), "FwKd": f(kd_, 5), "FwN": f(N_, 5),
                "FwKa": f(k * a, 5), "FwGamma": f(gamma, 5), "FwCeroZ": f(cero_z, 6),
                "FwCzUno": f(c1.real, 6), "FwCzMenosUno": f(cm1.real, 5),
                "FwErrTF": cientifico(err_tf), "FwErrSim": cientifico(err_sim),
                "FwFaseCont": f(fases[0], 5), "FwFaseTustin": f(fases[1], 5),
                "FwFasePrew": f(fases[2], 5), "FwFaseEuler": f(fases[3], 4),
                "FwMagCont": f(abs(Cc), 5), "FwMagTustin": f(abs(Ct), 5),
                "FwMagEuler": f(abs(Ce), 5), "FwNyq": f(np.pi / h, 4),
                "FwPoloT": f(1 / T, 4), "FwDosTh": f(2 * T / h, 3),
            })
            p_lev = np.sqrt(2 * fw_g / fw_x0)
            wgc_min = p_lev * np.sqrt(np.sqrt(a) - 1)
            print(f"     p = sqrt(2g/x0) = {p_lev:.4g} rad/s; estable si wgc > p*sqrt(sqrt(a)-1) = {wgc_min:.4g}")
            assert wgc > wgc_min
            macros.update({"FwPlev": f(p_lev, 3), "FwWgcMin": f(wgc_min, 3),
                           "FwRazonWgc": f(wgc / p_lev, 2)})
            # respuesta en frecuencia hasta casi la frecuencia de Nyquist pi/h
            w = np.logspace(-1, np.log10(0.999 * np.pi / h), 600)
            zz = np.exp(1j * w * h)
            C_c = C_adelanto(1j * w, k, a, T)
            C_t = Cz_ss(ss, zz)
            C_e = euler_atras_pd(kp_, kd_, N_, h)(zz)
            with open(AQUI / "bode_discreto.dat", "w") as fh:
                fh.write("w magC phC magT phT magE phE errT errE\n")
                ph = [np.degrees(np.angle(C_)) for C_ in (C_c, C_t, C_e)]
                for fila in zip(w, *[col for C_, ph_ in zip((C_c, C_t, C_e), ph)
                                     for col in (20 * np.log10(np.abs(C_)), ph_)],
                                ph[1] - ph[0], ph[2] - ph[0]):
                    fh.write(" ".join(f"{v:.6g}" for v in fila) + "\n")

    with open(AQUI / "valores.tex", "w") as fh:
        fh.write("% Archivo generado por verificacion_pd_adelanto.py -- no editar a mano\n")
        for nombre, valor in macros.items():
            fh.write(f"\\newcommand{{\\{nombre}}}{{{valor}}}\n")
    print("\nTodas las verificaciones pasaron. Escrito valores.tex, bode_ej*.dat y bode_discreto.dat")


if __name__ == "__main__":
    main()
