"""Model del BOM (config. AUTÒNOMA). Dades i fonts: LEDGER.md. Massa/cost/rendiment amb funcions provades a
calc/tests/test_bom.py. `write_workbook` genera l'Excel amb FÓRMULES (no valors a mà)."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from calc import loads
from cad import params as P

ROOT = Path(__file__).resolve().parents[1]
EUR_USD = 1.0880                # BCE 2026-12-09 (F-BCE)
PETG_G_CM3 = 1.27               # HIPÒTESI
PETG_EUR_PER_KG = 28.04         # Prusament PETG 1 kg, amb IVA, "In stock" 2026-12-10 (F-PRUSA)
BATT_MAH, BATT_USABLE = 650, 0.8   # 80 % utilitzable = HIPÒTESI
DATE = "2026-12-10"


@dataclass(frozen=True)
class Item:
    name: str
    action: str
    qty_board: int
    qty_buy: int
    mass_g: float
    mass_basis: str
    unit_eur: float | None
    note: str
    store: str = ""
    url: str = ""
    avail: str = ""

    def __post_init__(self):
        if self.qty_board < 0 or self.qty_buy < 0 or self.mass_g < 0:
            raise ValueError("quantitats i massa >= 0")
        if self.unit_eur is not None and self.unit_eur < 0:
            raise ValueError("preu >= 0")


def usd_to_eur(usd: float) -> float:
    if usd < 0:
        raise ValueError("import >= 0")
    return usd / EUR_USD


def _mount() -> dict:
    return json.loads((ROOT / "cad" / "mount_set.json").read_text(encoding="utf-8"))


def _frame_mass_g() -> float:
    from calc import frame
    return frame.frame_mass_g()


def _petg_item(label: str, key: str) -> Item:
    m = _mount()[key]["volume_mm3"] * 1e-3 * PETG_G_CM3
    return Item(label, "NOU", 1, 1, m, "CALCULAT", m / 1000.0 * PETG_EUR_PER_KG,
                "Impressió pròpia FDM; massa = volum sòlid (cota superior) × ρ; cost = només filament",
                "Prusa", "https://www.prusa3d.com/category/prusament-petg/", "In stock 2026-12-10")


ITEMS: list[Item] = [
    Item("Pixhawk 4", "REUTILITZA", 1, 0, 31.2, "FONT", 0.0, "Descatalogada; PX4 la suporta", "—",
         "https://docs.px4.io/main/en/flight_controller/pixhawk4.html"),
    Item("Mòdul potència Holybro PM06 V2", "NOU", 1, 1, 24.0, "FONT", usd_to_eur(20.99),
         "Preu INDICATIU: 20.99 USD de l'índex del cercador (la pàgina oficial torna HTTP 429, no llegida); "
         "compatibilitat amb Pixhawk 4 = HIPÒTESI; la FC no s'alimenta pel rail de servos",
         "Holybro", "https://holybro.com/products/micro-power-module-pm06-v2", "No verificada (HTTP 429)"),
    Item("ESC 4in1 DShot600 (model no identificat)", "REUTILITZA", 1, 0, 10.0, "HIPÒTESI", 0.0, "Motors a AUX 1-4 per DShot"),
    Item("Motor Flywoo NIN 1404 V2 2750KV (reutilitzats)", "REUTILITZA", 4, 0, 9.5, "HIPÒTESI", 0.0,
         "Massa 8.7–9.5 g segons botigues; motor C verificat bo al taller (gira al seu canal, 2026-12-10)"),
    Item("Motor de recanvi (no a bord)", "NOU", 0, 1, 0.0, "HIPÒTESI", 14.90, "Mateix model; risc d'estoc", "FPV24",
         "https://www.fpv24.com/en/flywoo/flywoo-nin-1404-v2-2750kv-fpv-motor-titanium", "1 Pieces available 2026-12-10"),
    Item("Hèlixs Gemfan 4024 2 pales", "REUTILITZA", 4, 0, 2.5, "HIPÒTESI", 0.0, "Preu de recanvis no trobat"),
    Item("Frame CF d'una peça (placa 3.3 mm amb els braços)", "REUTILITZA", 1, 0, _frame_mass_g(), "CALCULAT", 0.0,
         "Àrea en planta (mides_dron.jpg, HIPÒTESI ±3 mm) × gruix mesurat 3.3 mm × ρ CF 1407 kg/m³ (F-CF2); calc/frame.py"),
    Item("Receptor RC (ELRS/TBS)", "REUTILITZA", 1, 0, 2.0, "HIPÒTESI", 0.0, "Pilot de seguretat obligatori"),
    Item("Càmera FX nano 46", "RETIRA", 0, 0, 0.0, "FONT", 0.0, "No cal per a l'autonomia; estalvia massa"),
    Item("LiDAR LDROBOT LD19", "NOU", 1, 1, 47.0, "FONT", usd_to_eur(103.99),
         "103.99 USD → EUR amb BCE 1.0880; alt. Core Electronics 208.43 AUD", "RobotShop",
         "https://www.robotshop.com/products/hiwonder-ld19-d500-lidar-developer-kit-360-dtof-laser-scanner-supports-ros1-2-raspberry-pi-jetson-nano",
         "In stock 2026-12-10"),
    Item("Raspberry Pi Zero 2 W", "NOU", 1, 1, 12.0, "HIPÒTESI", 18.90,
         "Pes brut BerryBase = cota superior; 512 MB: SLAM al PC de terra (risc de latència → EKF2_EV_DELAY)", "BerryBase",
         "https://www.berrybase.de/en/raspberry-pi-zero-2-w", "Currently not available 2026-12-10"),
    Item("microSD 32 GB (SanDisk Ultra, SDSQUA4-032G-GN6MA)", "NOU", 1, 1, 0.5, "HIPÒTESI", 16.79,
         "Preu brut amb IVA; Bechtle ven només a empreses/sector públic (preu de referència)", "Bechtle AT",
         "https://www.bechtle.com/at-en/shop/sandisk-ultra-microsdhc-card-32gb--4550885--p", "27 items in stock 2026-12-10"),
    Item("BEC 5 V 3 A (Pi + LiDAR)", "NOU", 1, 1, 5.0, "HIPÒTESI", None, "PENDENT preu", "", "", "PENDENT"),
    Item("Bateria GNB 4S 650 mAh LiHV 120C XT30", "NOU", 1, 1, 70.0, "FONT", 19.90, "FPV24 recomana 4S 650–1000 mAh", "FPV24",
         "https://www.fpv24.com/en/fpv24/gaoneng-lipo-battery-4s-650mah-152v-120c-xt30", ">10 available 2026-12-10"),
    _petg_item("Coberta (PETG, 4.1)", "deck"),
    _petg_item("Placa inferior (PETG, 4.1)", "underplate"),
    _petg_item("Mast LiDAR (PETG, 4.1)", "mast"),
    Item(f"Ferreteria 4.1 (4×M3×{P.clamp_bolt_len():g} avellanat, 8 femelles M3, 4×M3×30, 4×M2×6)", "NOU", 1, 1, 8.0, "HIPÒTESI", None,
         "PENDENT preu; massa HIPÒTESI", "", "", "PENDENT"),
    Item("Cablejat, connectors, cargols", "REUTILITZA", 1, 0, 10.0, "HIPÒTESI", 0.0, "Sense font; inclou la cargoleria dels motors"),
]


def total_mass_g() -> float:
    return sum(i.qty_board * i.mass_g for i in ITEMS)


def total_cost_eur() -> tuple[float, int]:
    cost = sum(i.qty_buy * i.unit_eur for i in ITEMS if i.unit_eur is not None)
    pending = sum(1 for i in ITEMS if i.qty_buy > 0 and i.unit_eur is None)
    return cost, pending


def performance(mass_scale: float = 1.0) -> dict:
    """T/W, hover i autonomia. mass_scale = factor de sensibilitat sobre la massa (±10 %)."""
    d = loads.load_thrust_csv()
    f100 = loads.full_throttle_thrust_N(d)
    m = total_mass_g() * mass_scale / 1000.0
    per = m * loads.G0 / 4.0
    i_tot = 4.0 * loads.hover_current_A(d, per)
    return {"mass_kg": m, "f100_N": f100, "tw": loads.thrust_to_weight(4 * f100, m), "hover_N_per_motor": per,
            "hover_us": loads.hover_throttle_us(d, per), "hover_I_total_A": i_tot,
            "flight_min": loads.flight_time_min(BATT_MAH, BATT_USABLE, i_tot)}


def write_workbook(path) -> None:
    from openpyxl import Workbook
    from openpyxl.styles import Font

    wb = Workbook()
    ws = wb.active
    ws.title = "BOM"
    head = ["Component", "Acció", "Qt a bord", "Qt a comprar", "Massa/u [g]", "Base massa", "Preu/u [EUR]", "Botiga",
            "URL", "Disponibilitat (consulta " + DATE + ")", "Justificació / notes", "Massa a bord [g]", "Cost [EUR]"]
    ws.append(head)
    for c in ws[1]:
        c.font = Font(bold=True)
    for r, it in enumerate(ITEMS, start=2):
        ws.append([it.name, it.action, it.qty_board, it.qty_buy, it.mass_g, it.mass_basis,
                   it.unit_eur if it.unit_eur is not None else "PENDENT", it.store, it.url, it.avail, it.note,
                   f"=C{r}*E{r}", f'=IF(ISNUMBER(G{r}),D{r}*G{r},0)'])
    n = len(ITEMS) + 1
    ws.append([])
    ws.append(["TOTAL massa a bord [g]"] + [None] * 10 + [f"=SUM(L2:L{n})"])
    ws.append(["TOTAL cost de compra [EUR] (sense els PENDENT)"] + [None] * 11 + [f"=SUM(M2:M{n})"])
    ws.append(["Preus PENDENT (nº de línies)"] + [None] * 11 + [f'=COUNTIFS(G2:G{n},"PENDENT",D2:D{n},">0")'])
    ws.append(["Nota: base de massa HIPÒTESI = sense font (LEDGER). Les peces PETG usen volum sòlid (cota superior)."])
    t_mass, t_cost, t_pend = n + 2, n + 3, n + 4

    c = wb.create_sheet("Càlcul")
    p = performance()
    d = loads.load_thrust_csv()
    rows = [
        ("Massa total [kg]", f"=BOM!L{t_mass}/1000", "fórmula (suma de la columna L)"),
        ("Empenta màx. per motor F100 [N]", p["f100_N"], "HIPÒTESI: extrapolació lineal 3 últims punts de Tyto 4x94 (F-TYTO)"),
        ("Gravetat [m/s²]", loads.G0, "definició CGPM"),
        ("Empenta total [N]", "=4*B3", "4 motors"),
        ("Relació empenta/pes T/W", "=B5/(B2*B4)", "fórmula"),
        ("Empenta de hover per motor [N]", "=B2*B4/4", "fórmula"),
        ("Corrent total de hover [A]", p["hover_I_total_A"], "interpolació lineal sobre Tyto (calc/loads.py)"),
        ("Capacitat bateria [mAh]", BATT_MAH, "FONT (FPV24)"),
        ("Fracció utilitzable", BATT_USABLE, "HIPÒTESI"),
        ("Autonomia de vol estacionari [min]", "=B9/1000*B10/B8*60", "fórmula"),
        ("Acceleració de hover [µs]", p["hover_us"], "interpolació lineal sobre Tyto"),
        ("T/W amb massa +10 %", "=B5/(B2*1.1*B4)", "sensibilitat"),
        ("T/W amb massa −10 %", "=B5/(B2*0.9*B4)", "sensibilitat"),
    ]
    c.append(["Magnitud", "Valor", "Origen"])
    for r in rows:
        c.append(list(r))
    c.append(["Les cel·les no formulades es regeneren amb bom/build_bom.py; el temps de vol és de vol estacionari ideal."])
    wb.save(path)
