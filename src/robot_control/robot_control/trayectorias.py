#!/usr/bin/env python3
import shutil
import numpy as np
import pandas as pd
import os
import rclpy
from std_msgs.msg import Int32
from scipy.optimize import Bounds, linprog
from scipy.optimize import milp, LinearConstraint
import scipy.sparse as sp


# ===================== Helpers para identidad entre ejecuciones =====================
def load_R0_identity_excel(path="R_identity.xlsx"):
    """Devuelve lista de posiciones (base 1) en orden de robots, o None si no existe o no se pudo leer."""
    try:
        if os.path.isfile(path):
            arr = pd.read_excel(path, header=None).to_numpy().flatten()
            return [int(x) for x in arr if not pd.isna(x)]
    except Exception as e:
        print(f"Advertencia: no se pudo leer {path}: {e}")
    return None

def save_R_identity_excel(positions_base1, path="R_identity.xlsx"):
    """Guarda una fila con las posiciones finales (base 1) en el mismo orden de robots."""
    try:
        df = pd.DataFrame([positions_base1])
        df.to_excel(path, index=False, header=False)
    except Exception as e:
        print(f"Advertencia: no se pudo escribir {path}: {e}")
# ================================================================================


def compute_trajectories():
    choice = input("¿Quieres usar el último marcado obtenido? (s/n): ").lower()
    if choice == 's':
        m0 = pd.read_excel("MO.xlsx", header=None).to_numpy().T.flatten()
        R0_identity = load_R0_identity_excel("R_identity.xlsx")  # identidad previa (base 1), si existe
    else:
        if os.path.isfile("MO_inicial.xlsx"):
            m0 = pd.read_excel("MO_inicial.xlsx", header=None).to_numpy().T.flatten()
        else:
            m0 = pd.read_excel("MO.xlsx", header=None).to_numpy().T.flatten()
        R0_identity = None  # no forzamos identidad si no usamos el último marcado

    opcion = input('¿Deseas usar el marcado final desde "MF.xlsx" (s/n)? ').lower()
    if opcion == 's':
        mf = pd.read_excel("MF.xlsx", header=None).to_numpy().T.flatten()
    else:
        mf = np.zeros(len(m0), dtype=int)
        free_idx = np.setdiff1d(np.arange(len(m0)), np.where(m0 > 0)[0])
        if len(free_idx) >= int(np.sum(m0)):
            selected = np.random.choice(free_idx, size=int(np.sum(m0)), replace=False)
            mf[selected] = 1
        else:
            print("Advertencia: No hay suficientes lugares libres para asignar el marcado final aleatoriamente.")
        print('Marcado final generado aleatoriamente.')

    Post = pd.read_excel("POST.xlsx", header=None).to_numpy()
    Pre = pd.read_excel("PRE.xlsx", header=None).to_numpy()

    # Pasar identidad opcional
    Rob_trans, Rob_places, success, b = try_general_plan(m0, mf, Pre, Post, R0_identity=R0_identity)
    if success:
        print('Planificación general exitosa.')
    else:
        print('⚠️ Planificación general falló. Usando modo secuencial por pasos...')
        Rob_places, Rob_trans = plan_secuencial(int(b), m0, mf, Pre, Post, R0_identity=R0_identity)
        success = False  # modo secuencial

    for i in range(len(Rob_places)):
        for j in range(len(Rob_places[0])):
            if isinstance(Rob_places[i][j], (list, np.ndarray)) and len(Rob_places[i][j]) == 1:
                Rob_places[i][j] = Rob_places[i][j][0]

    return Rob_trans, Rob_places, success, b


def try_general_plan(m0, mf, Pre, Post, R0_identity=None):
    m0 = m0.reshape(-1, 1)
    mf = mf.reshape(-1, 1)
    C = Post - Pre
    nplaces = Pre.shape[0]
    ntrans = Pre.shape[1]
    nR = int(np.sum(m0))

    f = np.concatenate([np.ones(ntrans), [nR * 100 * np.sum(m0)]])
    Aeq = np.hstack([C, np.zeros((nplaces, 1))])
    beq = mf - m0
    Aineq = np.hstack([Post, -np.ones((nplaces, 1))])
    bineq = -m0.flatten()

    constraints = [
        LinearConstraint(A=Aeq, lb=beq.flatten(), ub=beq.flatten()),
        LinearConstraint(A=Aineq, ub=bineq.flatten())
    ]
    integrality = np.ones(len(f))
    res = milp(c=f, constraints=constraints, integrality=integrality, options={'disp': False})

    if res.success:
        sol = res.x
        exitflag = 1
    else:
        exitflag = -1

    b = np.ceil(sol[-1]) if res.success else 1
    if exitflag != 1 or b > 1:
        return [], [], False, b

    sigma = np.round(sol[:ntrans]).astype(int)

    place2trans = [np.where(Pre[p, :] > 0)[0] for p in range(nplaces)]

    # === Identidad inicial de robots ===
    if R0_identity is not None:
        R0 = np.array(R0_identity, dtype=int) - 1  # a base 0 en el mismo orden
    else:
        R0 = np.where(m0.flatten() > 0)[0]        # orden por lugar (como antes)
    nR = len(R0)

    robots_in_place = [[] for _ in range(nplaces)]
    for i in range(nR):
        robots_in_place[R0[i]].append(i)

    total_fires = int(np.sum(sigma))
    Rob_trans = [np.zeros(total_fires, dtype=int) for _ in range(nR)]
    idxT = np.zeros(nR, dtype=int)
    Rob_places = [np.zeros(total_fires + 1, dtype=int) for _ in range(nR)]
    idxP = np.ones(nR, dtype=int)
    for i in range(nR):
        Rob_places[i][0] = R0[i]

    firings = sigma.copy()
    marking = m0.flatten().copy()
    remaining = int(np.sum(firings))

    while remaining > 0:
        progressed = False
        non_empty = np.where(marking)[0]
        for p in non_empty:
            outs = place2trans[p]
            idx = np.where(firings[outs] > 0)[0]
            if len(idx) > 0 and len(robots_in_place[p]) > 0:
                t = outs[idx[0]]
                rob = robots_in_place[p].pop(0)
                newp_candidates = np.where(Post[:, t] > 0)[0]
                if len(newp_candidates) == 0:
                    return [], [], False, b
                newp = newp_candidates[0]
                robots_in_place[newp].append(rob)
                idxT[rob] += 1
                Rob_trans[rob][idxT[rob] - 1] = t
                idxP[rob] += 1
                Rob_places[rob][idxP[rob] - 1] = newp
                marking = marking + Post[:, t] - Pre[:, t]
                firings[t] -= 1
                remaining -= 1
                progressed = True
                break
        if not progressed:
            return [], [], False, b

    Rob_places_2D = [[Rob_places[i][:idxP[i]] for i in range(nR)]]

    if not os.path.isfile("MO_inicial.xlsx"):
        shutil.copyfile("MO.xlsx", "MO_inicial.xlsx")

    try:
        pd.DataFrame(mf.T).to_excel("MO.xlsx", index=False, header=False)
    except Exception as e:
        print(f"Error al escribir MO.xlsx: {e}")

    # === Guardar identidad final (base 1) ===
    final_positions_base1 = [int(Rob_places[i][idxP[i]-1]) + 1 for i in range(nR)]
    save_R_identity_excel(final_positions_base1, "R_identity.xlsx")

    return Rob_trans, Rob_places_2D, True, b


def plan_secuencial(num_intermediate, m0, mf, Pre, Post, R0_identity=None):
    C = Post - Pre
    nplaces, ntrans = Post.shape
    nR = int(np.sum(m0))

    Rob_places = None
    Rob_trans_all = None
    exitflag2 = False

    # ---------- MILP para obtener sigmas y marcas intermedias ----------
    while not exitflag2:
        total_vars = num_intermediate * (nplaces + ntrans)
        Aeq2 = np.zeros(((num_intermediate + 1) * nplaces, total_vars))
        Aineq2 = np.zeros((num_intermediate * nplaces, total_vars))

        f2 = np.hstack([np.zeros(nplaces), np.ones(ntrans)])

        Aeq2[0:nplaces, 0:nplaces] = np.eye(nplaces)
        Aeq2[0:nplaces, nplaces:nplaces+ntrans] = -C
        beq2 = m0.copy()

        Aineq2[0:nplaces, 0:nplaces] = 0
        Aineq2[0:nplaces, nplaces:nplaces+ntrans] = Post
        bineq2 = np.ones(nplaces) - m0

        bloque  = np.hstack([-np.eye(nplaces), np.zeros((nplaces, ntrans)), np.eye(nplaces), -C])
        bloque2 = np.hstack([ np.eye(nplaces), np.zeros((nplaces, ntrans + nplaces)), Post])

        for i in range(1, num_intermediate):
            coef = (num_intermediate - i + 1 + 1) * 10 * np.sum(m0)
            f2 = np.hstack([f2, np.zeros(nplaces), coef * np.ones(ntrans)])

            fila_start_eq = i * nplaces
            fila_end_eq   = (i + 1) * nplaces
            col_start_eq  = (i - 1) * (nplaces + ntrans)
            col_end_eq    = (i + 1) * (nplaces + ntrans)

            Aeq2[fila_start_eq:fila_end_eq, col_start_eq:col_end_eq] = bloque
            beq2 = np.hstack([beq2, np.zeros(nplaces)])

            fila_start_ineq = i * nplaces
            fila_end_ineq   = (i + 1) * nplaces
            col_start_ineq  = (i - 1) * (nplaces + ntrans)
            col_end_ineq    = (i + 1) * (nplaces + ntrans)

            Aineq2[fila_start_ineq:fila_end_ineq, col_start_ineq:col_end_ineq] = bloque2
            bineq2 = np.hstack([bineq2, np.ones(nplaces)])

        fila_start_eq = num_intermediate * nplaces
        fila_end_eq   = (num_intermediate + 1) * nplaces
        col_start_eq  = (num_intermediate - 1) * (nplaces + ntrans)
        col_end_eq    = col_start_eq + nplaces

        Aeq2[fila_start_eq:fila_end_eq, col_start_eq:col_end_eq] = np.eye(nplaces)
        beq2 = np.hstack([beq2, mf])

        lb = np.zeros(total_vars)
        ub = np.ones(total_vars)
        bounds = Bounds(lb, ub)

        integrality = np.ones(total_vars, dtype=int)

        lc_eq  = LinearConstraint(Aeq2, lb=beq2, ub=beq2)
        lc_ineq = LinearConstraint(Aineq2, lb=-np.inf, ub=bineq2)

        res = milp(c=f2, integrality=integrality, bounds=bounds, constraints=[lc_eq, lc_ineq])

        if res.success:
            exitflag2 = True
            sol2 = res.x
        else:
            num_intermediate += 1
            print(f"\nIncreasing num_intermediate to {num_intermediate}.")

    # ---------- Construcciones de salida ----------
    Rob_places     = [[None for _ in range(nR)] for _ in range(num_intermediate)]
    Rob_trans_all  = [[None for _ in range(nR)] for _ in range(num_intermediate)]

    # ======== IDENTIDAD ENTRE PASOS ========
    if R0_identity is None:
        R0_identity = list(np.where(m0 > 0)[0] + 1)  # base 1

    for i in range(num_intermediate):
        current_marking = np.zeros(nplaces, dtype=int)
        for p in R0_identity:
            current_marking[p - 1] = 1

        if num_intermediate == 1:
            current_sigma = np.round(sol2[nplaces:nplaces + ntrans])
        else:
            idx_sigma_start = (nplaces + ntrans) * i + nplaces
            idx_sigma_end   = idx_sigma_start + ntrans
            current_sigma   = np.round(sol2[idx_sigma_start:idx_sigma_end])

        feasible_sigma, Rob_placesS, Rob_transS, _ = sigma2trajectories(
            Pre, Post, current_marking, current_sigma, np.array(R0_identity)
        )
        if not feasible_sigma:
            raise RuntimeError('Something wrong happened!')

        for r in range(nR):
            Rob_places[i][r]    = Rob_placesS[r]     # lugares (base 1)
            Rob_trans_all[i][r] = Rob_transS[r]      # transiciones (base 1)

        # Siguiente paso: último lugar por robot (base 1)
        R0_identity = [Rob_placesS[r][-1] for r in range(nR)]

    print("\nPlanificación terminada.")
    # Marcado final
    marcado_final = np.zeros(nplaces, dtype=int)
    ultimo_paso = Rob_places[-1]
    for r in range(len(ultimo_paso)):
        ultimo_lugar = ultimo_paso[r][-1]
        marcado_final[ultimo_lugar - 1] = 1
    try:
        pd.DataFrame(marcado_final.T).to_excel("MO.xlsx", index=False, header=False)
    except Exception as e:
        print(f"Error al escribir MO.xlsx en plan_secuencial: {e}")

    # === Guardar identidad final (base 1) ===
    final_positions_base1 = [int(ultimo_paso[r][-1]) for r in range(nR)]
    save_R_identity_excel(final_positions_base1, "R_identity.xlsx")

    # Devolvemos también las transiciones por paso para que el main publique por pasos
    return Rob_places, Rob_trans_all


def sigma2trajectories(Pre, Post, m0, sigma, R0):
    P, T = Pre.shape
    Nr = int(np.sum(m0))

    place2trans = [np.where(Pre[p, :] > 0)[0] for p in range(P)]

    robotsInPlace = [[] for _ in range(P)]
    for i, place in enumerate(R0):
        robotsInPlace[place - 1].append(i)

    totalFires = int(np.sum(sigma))
    Rob_trans = [np.zeros(totalFires, dtype=int) for _ in range(Nr)]
    Rob_places = [np.zeros(totalFires + 1, dtype=int) for _ in range(Nr)]

    for i in range(Nr):
        Rob_places[i][0] = R0[i]

    Rob_positions = list(R0)

    firings = sigma.copy()
    marking = m0.copy()
    remain = int(np.sum(firings))
    feasible = True

    while remain > 0:
        progressed = False
        nonEmpty = np.where(marking > 0)[0]
        for p in nonEmpty:
            outs = place2trans[p]
            iOut_candidates = np.where(firings[outs] > 0)[0]
            if len(iOut_candidates) > 0:
                t_idx = iOut_candidates[0]
                t = outs[t_idx]

                rob = robotsInPlace[p].pop(0)

                newp_candidates = np.where(Post[:, t] > 0)[0]
                if len(newp_candidates) == 0:
                    print(f"Warning: Transition {t+1} has no output; spurious sigma.")
                    return False, None, None, None
                newp = newp_candidates[0]

                robotsInPlace[newp].append(rob)

                idxT = np.count_nonzero(Rob_trans[rob])
                Rob_trans[rob][idxT] = t + 1
                idxP = np.count_nonzero(Rob_places[rob])
                Rob_places[rob][idxP] = newp + 1
                Rob_positions[rob] = newp + 1

                marking = marking + Post[:, t] - Pre[:, t]
                firings[t] -= 1
                remain -= 1

                progressed = True
                break
        if not progressed:
            print("Warning: Deadlock detected, no enabled transition but firings left.")
            feasible = False
            break

    for i in range(Nr):
        last_T = np.count_nonzero(Rob_trans[i])
        Rob_trans[i] = Rob_trans[i][:last_T]
        last_P = np.count_nonzero(Rob_places[i])
        Rob_places[i] = Rob_places[i][:last_P]

    return feasible, Rob_places, Rob_trans, Rob_positions


def restaurar_m0():
    if os.path.isfile("MO.xlsx") and os.path.isfile("MO_inicial.xlsx"):
        os.remove("MO.xlsx")
    if os.path.isfile("MO_inicial.xlsx"):
        shutil.copyfile("MO_inicial.xlsx", "MO.xlsx")
        os.remove("MO_inicial.xlsx")


def main():
    try:
        while True:
            Rob_trans, Rob_places, success, _ = compute_trajectories()

            print("\nPlanificación terminada.")
            for i in range(len(Rob_places)):
                for j, traj in enumerate(Rob_places[i]):
                    if isinstance(traj, (np.ndarray, list)):
                        if success:
                            print(f"Robot {j + 1} (paso {i + 1}): lugares visitados (base 1): {np.array(traj) + 1}")
                        else:
                            print(f"Robot {j + 1} (paso {i + 1}): lugares visitados (base 1): {np.array(traj)}")
                    else:
                        if success:
                            print(f"Robot {j + 1} (paso {i + 1}): lugares visitados (base 1): {traj + 1}")
                        else:
                            print(f"Robot {j + 1} (paso {i + 1}): lugares visitados (base 1): {traj}")

            try:
                import rclpy, time
                from rclpy.node import Node
                from std_msgs.msg import Int32

                if not isinstance(Rob_trans, (list, tuple)) or len(Rob_trans) == 0:
                    print("No hay Rob_trans disponibles para publicar.")
                else:
                    if success:
                        # =============== PLAN GENERAL (multi-robot simultáneo) ===============
                        nR = len(Rob_places[0]) if len(Rob_places) > 0 else 0
                        # Secuencia real por robot (base 1)
                        seqs = []
                        for r in range(nR):
                            traj_places_r = Rob_places[0][r] if len(Rob_places[0]) > r else []
                            real_len_r = max(0, len(traj_places_r) - 1)
                            seq0 = Rob_trans[r][:real_len_r] if r < len(Rob_trans) else []
                            seqs.append([int(t) + 1 for t in seq0])  # a base 1

                        if all(len(s) == 0 for s in seqs):
                            print("Ningún robot tiene transiciones que publicar.")
                        else:
                            class MultiPubSub(Node):
                                def __init__(self, nR):
                                    super().__init__("pub_tr_multi")
                                    self.nR = nR
                                    self.pubs = []
                                    self.subs = []
                                    self.current = [None] * nR
                                    self.advance = [False] * nR
                                    for ridx in range(nR):
                                        self.pubs.append(self.create_publisher(Int32, f"/tr_rob{ridx+1}", 10))
                                        self.subs.append(
                                            self.create_subscription(
                                                Int32, f"/int_rob{ridx+1}", self._make_cb(ridx), 10
                                            )
                                        )
                                def _make_cb(self, ridx):
                                    def _cb(msg: Int32):
                                        if (self.current[ridx] is not None) and (msg.data == self.current[ridx]):
                                            self.advance[ridx] = True
                                    return _cb

                            # Mensaje de espera (plan general)
                            print("\nEsperando a que los robots alcancen los destinos...")

                            rclpy.init()
                            node = MultiPubSub(nR)

                            idx = [0] * nR
                            done = [False] * nR
                            for r in range(nR):
                                if len(seqs[r]) > 0:
                                    node.current[r] = seqs[r][0]
                                else:
                                    done[r] = True

                            next_pub = [time.monotonic()] * nR
                            while not all(done) and rclpy.ok():
                                now = time.monotonic()
                                for r in range(nR):
                                    if done[r]:
                                        continue
                                    if now >= next_pub[r]:
                                        msg = Int32()
                                        msg.data = node.current[r]
                                        node.pubs[r].publish(msg)
                                        next_pub[r] = now + 0.1  # 10 Hz
                                rclpy.spin_once(node, timeout_sec=0.05)
                                for r in range(nR):
                                    if done[r]:
                                        continue
                                    if node.advance[r]:
                                        node.advance[r] = False
                                        idx[r] += 1
                                        if idx[r] < len(seqs[r]):
                                            node.current[r] = seqs[r][idx[r]]
                                        else:
                                            node.current[r] = None
                                            done[r] = True

                            node.destroy_node()
                            rclpy.shutdown()

                            # Mensaje de finalización (plan general)
                            print("Robots en destino. Plan general finalizado.\n")
                        # ===================== FIN PLAN GENERAL =====================

                    else:
                        # =============== PLAN SECUENCIAL POR PASOS ===============
                        # Rob_trans = list[paso][robot] -> lista de transiciones (BASE 1)
                        num_pasos = len(Rob_trans)
                        nR = len(Rob_trans[0]) if num_pasos > 0 else 0

                        for paso in range(num_pasos):
                            # Secuencias de este paso (base 1 ya)
                            seqs_step = []
                            for r in range(nR):
                                seq_r = Rob_trans[paso][r] if Rob_trans[paso][r] is not None else []
                                seqs_step.append([int(t) for t in seq_r])

                            if all(len(s) == 0 for s in seqs_step):
                                print(f"Paso {paso+1}/{num_pasos}: sin movimientos. Finalizado.")
                                continue

                            class MultiPubSubStep(Node):
                                def __init__(self, nR):
                                    super().__init__(f"pub_tr_step_{paso+1}")
                                    self.nR = nR
                                    self.pubs = []
                                    self.subs = []
                                    self.current = [None] * nR
                                    self.advance = [False] * nR
                                    for ridx in range(nR):
                                        self.pubs.append(self.create_publisher(Int32, f"/tr_rob{ridx+1}", 10))
                                        self.subs.append(
                                            self.create_subscription(
                                                Int32, f"/int_rob{ridx+1}", self._make_cb(ridx), 10
                                            )
                                        )
                                def _make_cb(self, ridx):
                                    def _cb(msg: Int32):
                                        if (self.current[ridx] is not None) and (msg.data == self.current[ridx]):
                                            self.advance[ridx] = True
                                    return _cb

                            # Mensaje de espera por paso (plan secuencial)
                            print(f"\nPaso {paso+1}/{num_pasos}: esperando a que los robots alcancen los destinos...")

                            rclpy.init()
                            node = MultiPubSubStep(nR)

                            idx = [0] * nR
                            done = [False] * nR
                            for r in range(nR):
                                if len(seqs_step[r]) > 0:
                                    node.current[r] = seqs_step[r][0]
                                else:
                                    done[r] = True

                            next_pub = [time.monotonic()] * nR
                            while not all(done) and rclpy.ok():
                                now = time.monotonic()
                                for r in range(nR):
                                    if done[r]:
                                        continue
                                    if now >= next_pub[r]:
                                        msg = Int32()
                                        msg.data = node.current[r]
                                        node.pubs[r].publish(msg)
                                        next_pub[r] = now + 0.1  # 10 Hz
                                rclpy.spin_once(node, timeout_sec=0.05)
                                for r in range(nR):
                                    if done[r]:
                                        continue
                                    if node.advance[r]:
                                        node.advance[r] = False
                                        idx[r] += 1
                                        if idx[r] < len(seqs_step[r]):
                                            node.current[r] = seqs_step[r][idx[r]]
                                        else:
                                            node.current[r] = None
                                            done[r] = True

                            node.destroy_node()
                            rclpy.shutdown()

                            # Mensaje de finalización por paso
                            print(f"Paso {paso+1}/{num_pasos}: finalizado.")

                        # Mensaje de fin del plan secuencial completo
                        print("\nPlan secuencial completado.\n")
                        # ===================== FIN PLAN SECUENCIAL =====================

            except ImportError:
                print("ROS2 (rclpy) no está instalado. Saltando publicación en topics.")
            # ======================================================================

    except KeyboardInterrupt:
        print("\nEjecución detenida por el usuario.")


def main_loop():
    try:
        while True:
            main()
            cont = input("\n¿Quieres volver a ejecutar? (s para sí, cualquier otra tecla para salir): ").lower()
            if cont != 's':
                print("Saliendo del programa.")
                break
    except KeyboardInterrupt:
        print("\nEjecución detenida por el usuario.")


if __name__ == "__main__":
    main_loop()
