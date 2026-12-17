# config_columns.py
# Управление составом столбцов и расчётов при экспорте в CSV/XLSX.
# Модуль не зависит от UI — может использоваться из скриптов и тестов.

import copy

# Уровень 1: базовые столбцы (по одному)
BASE_COLUMNS = {
    "n": True, "Urms_V": True, "Irms_A": True, "P_W": True, "PF": True,
    "Freq_Hz": True, "I_THD_%": True, "Beg_deg": True, "Peak_deg": True,
    "End_deg": True,
}

# Уровень 2: мастер-переключатели групп гармоник
GROUPS_ENABLED = {
    "mA_W": True,
    "Current_A": True,
    "Current_pct": True,
}

# Уровень 3: отдельные гармоники (h0 — DC-составляющая)
HARMONICS_ON = {
    "mA_W":        sorted({3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31, 33, 35, 37, 39}),
    "Current_A":   sorted(set(range(2, 40))),
    "Current_pct": sorted({2, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 24, 25, 27, 29, 31, 33, 35, 37, 39}),
}

# Уровень 4: расчёты (доп. столбцы к каждой строке)
# Параметры:
#   enabled       — вкл/выкл
#   group         — mA_W | Current_A | Current_pct
#   parity        — "odd" | "even" | "any"
#   range         — (lo, hi) включительно
#   agg           — "max" | "min" | "mean"
#   threshold_pct — None или число: |v| >= threshold_pct
#   columns       — None или list[str]: свой список столбцов (перекрывает group/parity/range)
CALCULATIONS = {
    "max_harm_odd_15_39": {
        "enabled": True, "group": "Current_A", "parity": "odd",
        "range": (15, 39), "agg": "max", "threshold_pct": None, "columns": None,
    },
    "max_harm_even_8_40": {
        "enabled": True, "group": "Current_A", "parity": "even",
        "range": (8, 40), "agg": "max", "threshold_pct": None, "columns": None,
    },
    "max_harm_odd_11_39": {
        "enabled": True, "group": "Current_pct", "parity": "odd",
        "range": (11, 39), "agg": "max", "threshold_pct": None, "columns": None,
    },
}

# Значения по умолчанию (для кнопки «Сбросить»)
DEFAULT_BASE_COLUMNS   = copy.deepcopy(BASE_COLUMNS)
DEFAULT_GROUPS_ENABLED = copy.deepcopy(GROUPS_ENABLED)
DEFAULT_HARMONICS_ON   = copy.deepcopy(HARMONICS_ON)
DEFAULT_CALCULATIONS   = copy.deepcopy(CALCULATIONS)


def build_keep_columns() -> list[str]:
    """Итоговый список столбцов для экспорта с учётом всех переключателей."""
    cols = [c for c, on in BASE_COLUMNS.items() if on]
    for group, master in GROUPS_ENABLED.items():
        if not master:
            continue
        cols += [f"{group}_h{h}" for h in HARMONICS_ON[group]]
    return cols


def enabled_calculations() -> dict:
    """Активные расчёты."""
    return {n: s for n, s in CALCULATIONS.items() if s.get("enabled")}


def reset_to_default() -> None:
    """Сбросить переключатели к значениям по умолчанию."""
    BASE_COLUMNS.clear();   BASE_COLUMNS.update(copy.deepcopy(DEFAULT_BASE_COLUMNS))
    GROUPS_ENABLED.clear(); GROUPS_ENABLED.update(copy.deepcopy(DEFAULT_GROUPS_ENABLED))
    HARMONICS_ON.clear();   HARMONICS_ON.update(copy.deepcopy(DEFAULT_HARMONICS_ON))
    CALCULATIONS.clear();   CALCULATIONS.update(copy.deepcopy(DEFAULT_CALCULATIONS))
