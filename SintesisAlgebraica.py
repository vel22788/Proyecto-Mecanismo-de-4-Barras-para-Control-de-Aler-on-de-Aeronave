import math

# ---------- util ----------

def deg2rad(deg):
    return deg * math.pi / 180.0

def rad2deg(rad):
    return rad * 180.0 / math.pi

# ---------- POSICIÓN ----------

def fourbar_position(a, b, c, d, theta2_deg):
    """4 barras: devuelve pares (θ3, θ4) en grados."""
    th2 = deg2rad(theta2_deg)
    K1 = d / a
    K2 = d / c
    K3 = (a*a - b*b + c*c + d*d) / (2*a*c)
    K4 = d / b
    K5 = (c*c - d*d - a*a - b*b) / (2*a*b)

    cos2 = math.cos(th2)
    sin2 = math.sin(th2)

    # θ4
    A = cos2 - K1 - K2*cos2 + K3
    B = -2 * sin2
    C = K1 - (K2 + 1)*cos2 + K3
    disc4 = B*B - 4*A*C
    theta4_sols = []
    if disc4 >= 0 and abs(A) > 1e-12:
        root = math.sqrt(disc4)
        for sgn in (+1, -1):
            t = (-B + sgn*root) / (2*A)
            theta4_sols.append(2*math.atan(t))

    # θ3
    D = cos2 - K1 + K4*cos2 + K5
    E = -2 * sin2
    F = K1 + (K4 - 1)*cos2 + K5
    disc3 = E*E - 4*D*F
    theta3_sols = []
    if disc3 >= 0 and abs(D) > 1e-12:
        root = math.sqrt(disc3)
        for sgn in (+1, -1):
            t = (-E + sgn*root) / (2*D)
            theta3_sols.append(2*math.atan(t))

    res = []
    for i in range(min(len(theta3_sols), len(theta4_sols))):
        res.append((rad2deg(theta3_sols[i]), rad2deg(theta4_sols[i])))
    return res


def slider_mc_from_theta2(a, b, c, theta2_deg):
    """Manivela–corredora: entrada θ2 → (θ3, d)."""
    th2 = deg2rad(theta2_deg)
    s = (a*math.sin(th2) - c) / b
    if abs(s) > 1:
        return []

    th3_1 = math.asin(s)
    th3_2 = math.pi - th3_1

    res = []
    for th3 in (th3_1, th3_2):
        d = a*math.cos(th2) - b*math.cos(th3)
        res.append((rad2deg(th3), d))
    return res


def slider_cm_from_d(a, b, c, d):
    """
    Posición corredera–manivela:
    entrada: a, b, c, d → pares (θ2, θ3) en grados.
    """
    K1 = a*a - b*b + c*c + d*d
    K2 = -2*a*c
    K3 = -2*a*d

    A = K1 - K3
    B = 2*K2
    C = K1 + K3

    disc = B*B - 4*A*C
    sols = []
    if disc < 0 or abs(A) < 1e-12:
        return sols

    root = math.sqrt(disc)
    for sgn in (+1, -1):
        t = (-B + sgn*root) / (2*A)
        th2 = 2*math.atan(t)

        s = (a*math.sin(th2) - c) / b
        if abs(s) <= 1:
            th3a = math.asin(s)
            th3b = math.pi - th3a
            sols.append((rad2deg(th2), rad2deg(th3a)))
            sols.append((rad2deg(th2), rad2deg(th3b)))
    return sols


def slider_mc_invertido_from_theta2(a, c, d, gamma_deg, theta2_deg):
    """Manivela–corredora invertido: entrada θ2 → (θ3, θ4)."""
    th2 = deg2rad(theta2_deg)
    gam = deg2rad(gamma_deg)

    P = a*math.sin(th2)*math.sin(gam) + (a*math.cos(th2) - d)*math.cos(gam)
    Q = -a*math.sin(th2)*math.cos(gam) + (a*math.cos(th2) - d)*math.sin(gam)
    R = -c*math.sin(gam)
    S = R - Q
    T = 2*P
    U = Q + R

    disc = T*T - 4*S*U
    res = []
    if disc >= 0 and abs(S) > 1e-12:
        root = math.sqrt(disc)
        for sgn in (+1, -1):
            t = (-T + sgn*root) / (2*S)
            th4 = 2*math.atan(t)
            th3 = th4 + gam
            res.append((rad2deg(th3), rad2deg(th4)))
    return res


# ---------- ÁNGULO DE TRANSMISIÓN ----------

def angulo_transmision(theta3_deg, theta4_deg):
    th3 = deg2rad(theta3_deg)
    th4 = deg2rad(theta4_deg)
    theta_t = abs(th4 - th3)
    if theta_t > math.pi:
        theta_t = 2*math.pi - theta_t
    if theta_t < math.pi/2:
        mu = theta_t
    else:
        mu = math.pi - theta_t
    return rad2deg(mu)


# ---------- VELOCIDAD – LAZO VECTORIAL ----------

def vel_4bar(a, b, c, theta2_deg, theta3_deg, theta4_deg, omega2):
    """4 barras: ω3, ω4 y vA, vB en (vx, vy)."""
    th2, th3, th4 = map(deg2rad, (theta2_deg, theta3_deg, theta4_deg))

    denom3 = b*math.sin(th3 - th4)
    denom4 = c*math.sin(th4 - th3)
    if abs(denom3) < 1e-12 or abs(denom4) < 1e-12:
        raise ValueError("División por cero en ecuaciones de velocidad.")

    omega3 = (a*omega2*math.sin(th4 - th2)) / denom3
    omega4 = (a*omega2*math.sin(th2 - th3)) / denom4

    vAx = -a*omega2*math.sin(th2)
    vAy =  a*omega2*math.cos(th2)

    vBx = -c*omega4*math.sin(th4)
    vBy =  c*omega4*math.cos(th4)

    return omega3, omega4, vAx, vAy, vBx, vBy


def vel_manivela_corredora(a, b, theta2_deg, theta3_deg, omega2):
    """
    Manivela–corredora:
    entrada: a, b, θ2, θ3, ω2
    salida: ω3, d·, vA, vAB, vB (todas como vx, vy)
    """
    th2, th3 = map(deg2rad, (theta2_deg, theta3_deg))

    denom = b*math.cos(th3)
    if abs(denom) < 1e-12:
        raise ValueError("cos(theta3) ≈ 0.")

    omega3 = (a*math.cos(th2) / denom) * omega2
    d_dot  = -a*omega2*math.sin(th2) + b*omega3*math.sin(th3)

    vAx = -a*omega2*math.sin(th2)
    vAy =  a*omega2*math.cos(th2)

    vABx = -b*omega3*math.sin(th3)
    vABy =  b*omega3*math.cos(th3)

    vBx = d_dot
    vBy = 0.0

    return omega3, d_dot, vAx, vAy, vABx, vABy, vBx, vBy


def vel_corredora_manivela(a, b, c, d, theta2_deg, theta3_deg, d_dot):
    """
    CORREDERA–MANIVELA:
    entradas: a, b, c, d, d·, θ2, θ3
    salidas: ω2, ω3, vA, vAB, vB (vx,vy).
    """
    th2, th3 = map(deg2rad, (theta2_deg, theta3_deg))

    denom2 = a * (-math.sin(th2) + math.cos(th2) * math.tan(th3))
    if abs(denom2) < 1e-12:
        raise ValueError("Denominador ≈ 0 al calcular ω2.")

    omega2 = d_dot / denom2
    omega3 = (a*math.cos(th2) / (b*math.cos(th3))) * omega2

    vAx = -a*omega2*math.sin(th2)
    vAy =  a*omega2*math.cos(th2)

    vABx = -b*omega3*math.sin(th3)
    vABy =  b*omega3*math.cos(th3)

    vBx = d_dot
    vBy = 0.0

    return omega2, omega3, vAx, vAy, vABx, vABy, vBx, vBy


def vel_corredora_manivela_inv(a, c, d,
                               theta2_deg, theta3_deg, theta4_deg,
                               gamma_deg, omega2):
    """
    CORREDERA–MANIVELA INVERTIDO (lazo vectorial):
    Entradas: a, c, d, θ2, θ3, θ4, γ, ω2
    Salidas: ω4, b·, vA, vB4, vB (vx,vy).
    """
    th2 = deg2rad(theta2_deg)
    th3 = deg2rad(theta3_deg)
    th4 = deg2rad(theta4_deg)
    gam = deg2rad(gamma_deg)

    # b por geometría (posición):
    denom_bgeom = math.sin(th3)
    if abs(denom_bgeom) < 1e-12:
        raise ValueError("sin(theta3) ≈ 0 al calcular b.")
    b = (a*math.sin(th2) - c*math.sin(th4)) / denom_bgeom

    # ω4
    denom = b + c*math.cos(gam)
    if abs(denom) < 1e-12:
        raise ValueError("b + c*cos(gamma) ≈ 0.")
    omega4 = (a*omega2*math.cos(th2 - th3)) / denom

    # b·
    denom_bdot = math.cos(th3)
    if abs(denom_bdot) < 1e-12:
        raise ValueError("cos(theta3) ≈ 0 en b·.")
    b_dot = (-a*omega2*math.sin(th2)
             + omega4*(b*math.sin(th3) + c*math.sin(th4))) / denom_bdot

    # VA
    vAx = -a*omega2*math.sin(th2)
    vAy =  a*omega2*math.cos(th2)

    # VB4 (punto en eslabón 4)
    vB4x = -c*omega4*math.sin(th4)
    vB4y =  c*omega4*math.cos(th4)

    # velocidad de la corredera sobre el riel (ángulo γ)
    vBx = b_dot*math.cos(gam)
    vBy = b_dot*math.sin(gam)

    return omega4, b_dot, vAx, vAy, vB4x, vB4y, vBx, vBy


# ---------- VELOCIDAD – CIV ----------

def vel_civ_4bar(omega2, O2A, AI13, BI13, BO4, CI13=None):
    vA = omega2 * O2A
    omega3 = vA / AI13
    vB = omega3 * BI13
    omega4 = vB / BO4
    res = {"omega3": omega3, "omega4": omega4, "vA": vA, "vB": vB}
    if CI13 is not None:
        res["vC"] = omega3 * CI13
    return res


# ---------- MENÚS ----------

def menu_posicion():
    print("\n--- ANÁLISIS DE POSICIÓN ---")
    print("1) 4 barras (manivela–balancín)")
    print("2) Manivela–corredora")
    print("3) Corredora–manivela")
    print("4) Manivela–corredora invertida")
    op = input("Elige opción: ")

    if op == "1":
        a = float(input("a (eslabón 2): "))
        b = float(input("b (eslabón 3): "))
        c = float(input("c (eslabón 4): "))
        d = float(input("d (bastidor): "))
        th2 = float(input("θ2 en grados: "))
        sols = fourbar_position(a, b, c, d, th2)
        if not sols:
            print("No hay soluciones reales.")
        else:
            for i,(t3,t4) in enumerate(sols, start=1):
                print(f"Config {i}: θ3 = {t3:.3f}°, θ4 = {t4:.3f}°")

    elif op == "2":
        a = float(input("a (manivela): "))
        b = float(input("b (acoplador): "))
        c = float(input("c (offset, usar 0 si no hay): "))
        th2 = float(input("θ2 en grados: "))
        sols = slider_mc_from_theta2(a, b, c, th2)
        if not sols:
            print("No hay soluciones reales.")
        else:
            for i,(t3,d) in enumerate(sols, start=1):
                print(f"Config {i}: θ3 = {t3:.3f}°, d = {d:.3f}")

    elif op == "3":
        a = float(input("a (manivela): "))
        b = float(input("b (acoplador): "))
        c = float(input("c (offset, usar 0 si no hay): "))
        d = float(input("d (posición corredera): "))
        sols = slider_cm_from_d(a, b, c, d)
        if not sols:
            print("No hay soluciones reales.")
        else:
            for i,(t2,t3) in enumerate(sols, start=1):
                print(f"Sol {i}: θ2 = {t2:.3f}°, θ3 = {t3:.3f}°")

    elif op == "4":
        a = float(input("a (eslabón 2): "))
        c = float(input("c (eslabón 4): "))
        d = float(input("d (O2O4): "))
        gamma = float(input("γ (ángulo del riel) en grados: "))
        th2 = float(input("θ2 en grados: "))
        sols = slider_mc_invertido_from_theta2(a, c, d, gamma, th2)
        if not sols:
            print("No hay soluciones reales.")
        else:
            for i,(t3,t4) in enumerate(sols, start=1):
                print(f"Config {i}: θ3 = {t3:.3f}°, θ4 = {t4:.3f}°")


def menu_velocidad_vectorial():
    print("\n--- VELOCIDAD (LAZO VECTORIAL) ---")
    print("1) 4 barras (manivela–balancín)")
    print("2) Manivela–corredora (entrada ω2)")
    print("3) Corredora–manivela (entrada d·)")
    print("4) Corredora–manivela invertido")
    op = input("Elige opción: ")

    if op == "1":
        a = float(input("a: "))
        b = float(input("b: "))
        c = float(input("c: "))
        th2 = float(input("θ2 (deg): "))
        th3 = float(input("θ3 (deg): "))
        th4 = float(input("θ4 (deg): "))
        omega2 = float(input("ω2 (rad/s): "))
        try:
            omega3, omega4, vAx, vAy, vBx, vBy = vel_4bar(
                a, b, c, th2, th3, th4, omega2
            )
            print(f"ω3 = {omega3:.4f} rad/s, ω4 = {omega4:.4f} rad/s")
            print(f"v_Ax = {vAx:.4f}, v_Ay = {vAy:.4f}")
            print(f"v_Bx = {vBx:.4f}, v_By = {vBy:.4f}")
        except ValueError as e:
            print("Error:", e)

    elif op == "2":
        a = float(input("a (manivela): "))
        b = float(input("b (acoplador): "))
        th2 = float(input("θ2 (deg): "))
        th3 = float(input("θ3 (deg): "))
        omega2 = float(input("ω2 (rad/s): "))
        try:
            omega3, d_dot, vAx, vAy, vABx, vABy, vBx, vBy = vel_manivela_corredora(
                a, b, th2, th3, omega2
            )
            print(f"ω3 = {omega3:.4f} rad/s")
            print(f"d· (vel. corredera) = {d_dot:.4f}")
            print(f"v_Ax = {vAx:.4f}, v_Ay = {vAy:.4f}")
            print(f"v_ABx = {vABx:.4f}, v_ABy = {vABy:.4f}")
            print(f"v_Bx = {vBx:.4f}, v_By = {vBy:.4f}")
        except ValueError as e:
            print("Error:", e)

    elif op == "3":
        a = float(input("a (manivela): "))
        b = float(input("b (acoplador): "))
        c = float(input("c (offset): "))
        d = float(input("d (posición corredera): "))
        th2 = float(input("θ2 (deg): "))
        th3 = float(input("θ3 (deg): "))
        d_dot = float(input("d· (velocidad de la corredera): "))
        try:
            omega2, omega3, vAx, vAy, vABx, vABy, vBx, vBy = vel_corredora_manivela(
                a, b, c, d, th2, th3, d_dot
            )
            print(f"ω2 = {omega2:.4f} rad/s, ω3 = {omega3:.4f} rad/s")
            print(f"v_Ax = {vAx:.4f}, v_Ay = {vAy:.4f}")
            print(f"v_ABx = {vABx:.4f}, v_ABy = {vABy:.4f}")
            print(f"v_Bx = {vBx:.4f}, v_By = {vBy:.4f}")
        except ValueError as e:
            print("Error:", e)

    elif op == "4":
        a = float(input("a (eslabón 2): "))
        c = float(input("c (eslabón 4): "))
        d = float(input("d (O2O4): "))
        th2 = float(input("θ2 (deg): "))
        th3 = float(input("θ3 (deg): "))
        th4 = float(input("θ4 (deg): "))
        gamma = float(input("γ (ángulo del riel, deg): "))
        omega2 = float(input("ω2 (rad/s): "))
        try:
            omega4, b_dot, vAx, vAy, vB4x, vB4y, vBx, vBy = vel_corredora_manivela_inv(
                a, c, d, th2, th3, th4, gamma, omega2
            )
            print(f"ω4 = {omega4:.4f} rad/s")
            print(f"b· (vel. corredera) = {b_dot:.4f}")
            print(f"v_Ax = {vAx:.4f}, v_Ay = {vAy:.4f}")
            print(f"v_B4x = {vB4x:.4f}, v_B4y = {vB4y:.4f}")
            print(f"v_Bx (slider) = {vBx:.4f}, v_By = {vBy:.4f}")
        except ValueError as e:
            print("Error:", e)


def menu_civ():
    print("\n--- VELOCIDAD POR CIV (4 barras) ---")
    omega2 = float(input("ω2 (rad/s): "))
    O2A = float(input("O2A (longitud eslabón 2): "))
    AI13 = float(input("AI13 (distancia de A al CIV I13): "))
    BI13 = float(input("BI13 (distancia de B al CIV I13): "))
    BO4 = float(input("BO4 (longitud eslabón 4): "))
    usar_C = input("¿Quieres velocidad de un punto C? (s/n): ")
    if usar_C.lower() == "s":
        CI13 = float(input("CI13 (distancia de C al CIV I13): "))
    else:
        CI13 = None
    res = vel_civ_4bar(omega2, O2A, AI13, BI13, BO4, CI13)
    print(f"ω3 = {res['omega3']:.4f} rad/s")
    print(f"ω4 = {res['omega4']:.4f} rad/s")
    print(f"v_A = {res['vA']:.4f}")
    print(f"v_B = {res['vB']:.4f}")
    if 'vC' in res:
        print(f"v_C = {res['vC']:.4f}")


def main():
    while True:
        print("\n=== MENÚ PRINCIPAL – SÍNTESIS ALGEBRAICA ===")
        print("1) Análisis de posición")
        print("2) Ángulo de transmisión")
        print("3) Velocidad (lazo vectorial)")
        print("4) Velocidad (CIV, 4 barras)")
        print("0) Salir")
        op = input("Elige opción: ")

        if op == "1":
            menu_posicion()
        elif op == "2":
            th3 = float(input("θ3 (deg): "))
            th4 = float(input("θ4 (deg): "))
            mu = angulo_transmision(th3, th4)
            print(f"μ = {mu:.3f}°")
        elif op == "3":
            menu_velocidad_vectorial()
        elif op == "4":
            menu_civ()
        elif op == "0":
            print("Saliendo...")
            break
        else:
            print("Opción no válida.")

if __name__ == "__main__":
    main()
