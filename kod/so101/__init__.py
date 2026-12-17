"""
so101 paketi: SO-ARM101 için yardımcı modüller.

- kinematik.py : URDF tabanlı ileri/ters kinematik, Jacobian, açı dönüşümleri
- robot.py     : LeRobot sınıflarını saran ince katman (+ robotsuz SimKol)
- gorsel.py    : matplotlib ile 3B çubuk model görselleştirme

Bu dosya ayrıca Windows konsolunda Türkçe karakterlerin düzgün
görünmesi için stdout/stderr kodlamasını UTF-8 yapmayı dener.
"""

import sys

for _akis in (sys.stdout, sys.stderr):
    try:
        _akis.reconfigure(encoding="utf-8")
    except Exception:  # bazı ortamlarda (ör. IDLE) reconfigure yoktur
        pass
