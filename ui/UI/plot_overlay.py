"""The boxes the main window shows over a plot whose calibrated values are
hidden: "No sensor / fault" (sensor_fault.py), "50 kg cell not fitted" and
"1000 kg cell not calibrated". Show raw always plots the raw channel instead,
so the wiring can be checked."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import pyqtgraph as pg
from PyQt6 import QtWidgets

import sensor_fault as F
import theme as T

# plot key -> sensor_fault channel, raw channel name for the hint
PLOT_CHANNELS = {"kg50": ("ch0", "ch0 volts"), "kg1000": ("ch1", "ch1 volts"), "psi": ("pt", "counts")}


@dataclass(frozen=True)
class PlotMessage:
    kind: str       # fault | not_fitted | not_calibrated
    title: str
    detail: str

    @property
    def badge(self) -> tuple[str, str]:
        return {"fault": ("FAULT", "danger"), "not_fitted": ("NOT FITTED", "muted"),
                "not_calibrated": ("NOT CALIBRATED", "warn")}[self.kind]


def plot_message(key: str, *, faults: dict, cal_valid: Optional[dict], kg50_absent: bool,
                 pt_name: str = "PT", pt_off: bool = False) -> Optional[PlotMessage]:
    """Why plot `key` (kg50 | kg1000 | psi) shows no calibrated values, None
    when it does. A fault wins over a missing calibration."""
    ch, raw = PLOT_CHANNELS[key]
    f = (faults or {}).get(ch) or {}
    name = {"kg50": "50 kg cell", "kg1000": "1000 kg cell", "psi": pt_name}[key]
    if f.get("fault") and not (key == "psi" and pt_off):
        why = F.REASON_TEXT.get(f.get("reason", ""), "")
        return PlotMessage("fault", f"{name}: no sensor / fault",
                           f"{why}. No {'psi' if key == 'psi' else 'kg'} values are recorded or sent to the "
                           f"ground station until it reads clean for {F.RECOVER_S:g} s. Show raw plots its {raw}.")
    if key == "kg50" and kg50_absent:
        return PlotMessage("not_fitted", "50 kg cell not fitted",
                           "No 50 kg (ch0) calibration loaded. If the cell is fitted, calibrate it under "
                           "Calibration; Show raw plots its ch0 volts.")
    if key == "kg1000" and cal_valid is not None and not cal_valid.get("ch1"):
        return PlotMessage("not_calibrated", "1000 kg cell not calibrated",
                           "No 1000 kg (ch1) calibration loaded. Calibrate it under Calibration; Show raw "
                           "plots its ch1 volts.")
    return None


class PlotOverlay:
    """A centred box in a plot's view area (pixel coordinates)."""

    def __init__(self, plot) -> None:
        self.plot = plot
        self.box = QtWidgets.QGraphicsRectItem(plot.vb)
        self.box.setBrush(pg.mkBrush(T.PANEL_BACKGROUND_ALT))
        self.text = QtWidgets.QGraphicsTextItem(self.box)
        self.box.setFlag(QtWidgets.QGraphicsItem.GraphicsItemFlag.ItemClipsChildrenToShape)
        self.box.setZValue(1000)
        self.box.hide()
        self.message: Optional[PlotMessage] = None
        plot.vb.sigResized.connect(self.place)

    def show(self, message: Optional[PlotMessage]) -> None:
        if message != self.message:
            self.message = message
            if message is not None:
                fault = message.kind == "fault"
                self.box.setPen(pg.mkPen(T.ERROR_BORDER if fault else T.WARNING_BORDER, width=1))
                colour = T.ERROR_TEXT if fault else T.WARNING_TEXT
                self.text.setHtml(
                    f"<div align='center'><span style='color:{colour};font-size:{T.TEXT_LG}px;font-weight:700'>"
                    f"{message.title}</span><br><span style='color:{T.TEXT_MUTED};font-size:{T.TEXT_XS}px'>"
                    f"{message.detail}</span></div>")
                self.place()
        self.box.setVisible(message is not None)

    def isVisible(self) -> bool:  # noqa: N802 (Qt naming, as the item)
        return self.box.isVisible()

    def sceneBoundingRect(self):  # noqa: N802
        return self.box.sceneBoundingRect()

    def place(self, *_args) -> None:
        r = self.plot.vb.rect()
        t = self.text
        t.setTextWidth(max(120.0, min(560.0, r.width() - 32)))
        br = t.boundingRect()
        w, h = br.width() + 16, min(br.height() + 8, max(r.height() - 4, 20.0))
        self.box.setRect(0, 0, w, h)
        t.setPos(8, 4)
        self.box.setPos(r.center().x() - w / 2, r.center().y() - h / 2)
