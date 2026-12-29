# HELIX 17860 - BIOBUZZ

## Potentiometru turela (V), masurat 29 Dec 2026
- 0.750 - fata
- 1.146 - dreapta (lateral)
- 1.648 - spate
- 0.530 - limita minima
- 2.000 - limita maxima

Valorile sunt in `Calib.java`. Le schimbi de mana? Pune si un `POT_SET` mai mare, altfel robotul poate incarca valorile vechi din `robot_calib.txt`.
Codul opreste turela putin inainte de limite: 0.57 V si 1.91 V.
