"""The main window's "Ground station" section and the "Pair with station" dialog.

The HTFP only sends data to the ground station (live ingest and the launch-file
upload); the station never sequences or controls it. See gs_pairing.py.
"""
from __future__ import annotations

import threading
from typing import Callable, Optional

from PyQt6 import QtCore, QtWidgets

import gs_link
import gs_pairing
from theme import button, card, label, set_prop

PAIR_HELP = (
    "In the GS app open Settings › Ground Station › Pair extra hardware and type the code it shows "
    "(XXXX-XXXX) with the station's address.\n"
    "Use http://<station>:3000: the station then tells this HTFP its certificate, and the link moves to "
    "https pinned to that certificate. To pair over https:// directly you need the station's CA file "
    "(--gs-ca-file) or “Ignore certificate”.")


class _PairCall(QtCore.QObject):
    done = QtCore.pyqtSignal(object)      # Pairing or PairingError


class PairDialog(QtWidgets.QDialog):
    """Station URL + pairing code + device name; claims the code in the
    background and stores the pairing on success."""

    def __init__(self, store: gs_pairing.PairingStore, *, url: str = "", ca_file: Optional[str] = None,
                 parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Pair with ground station")
        self.setModal(True)
        self.setMinimumWidth(480)
        self.store = store
        self.ca_file = ca_file
        self.result_pairing: Optional[gs_pairing.Pairing] = None
        lay = QtWidgets.QVBoxLayout(self)
        lay.setSpacing(10)
        hint = label(PAIR_HELP, "secondary")
        hint.setWordWrap(True)
        lay.addWidget(hint)
        form = QtWidgets.QFormLayout()
        self.url_edit = QtWidgets.QLineEdit(url or "")
        self.url_edit.setPlaceholderText("http://<station>:3000")
        self.code_edit = QtWidgets.QLineEdit()
        self.code_edit.setPlaceholderText("XXXX-XXXX")
        self.code_edit.setMaxLength(12)
        self.name_edit = QtWidgets.QLineEdit(gs_pairing.default_device_name())
        self.name_edit.setMaxLength(64)
        form.addRow("Station URL", self.url_edit)
        form.addRow("Pairing code", self.code_edit)
        form.addRow("This HTFP's name", self.name_edit)
        lay.addLayout(form)
        self.insecure_box = QtWidgets.QCheckBox("Ignore certificate for this pairing (insecure, https only)")
        self.insecure_box.setToolTip("Only for pairing over https:// to a station whose certificate this computer "
                                     "does not trust. The certificate used is then pinned.")
        lay.addWidget(self.insecure_box)
        self.https_box = QtWidgets.QCheckBox("Then use https with the station's pinned certificate")
        self.https_box.setChecked(True)
        self.https_box.setToolTip("When pairing over http and the station has https: later traffic goes over "
                                  "https, accepted only with the certificate the station reported.")
        lay.addWidget(self.https_box)
        self.msg = label("", notice="info")
        self.msg.setWordWrap(True)
        self.msg.hide()
        lay.addWidget(self.msg)
        buttons = QtWidgets.QHBoxLayout()
        buttons.addStretch(1)
        self.cancel_btn = button("Cancel")
        self.cancel_btn.clicked.connect(self.reject)
        self.pair_btn = button("Pair", "accent")
        self.pair_btn.setDefault(True)
        self.pair_btn.clicked.connect(self.start_pairing)
        buttons.addWidget(self.cancel_btn)
        buttons.addWidget(self.pair_btn)
        lay.addLayout(buttons)
        self._call = _PairCall(self)
        self._call.done.connect(self._on_done, QtCore.Qt.ConnectionType.QueuedConnection)
        self.url_edit.textChanged.connect(self._sync)
        self._sync()

    def _sync(self) -> None:
        https = self.url_edit.text().strip().lower().startswith("https:")
        self.insecure_box.setEnabled(https)
        if not https:
            self.insecure_box.setChecked(False)
        self.https_box.setEnabled(not https)

    def _show(self, text: str, tone: str) -> None:
        self.msg.setText(text)
        set_prop(self.msg, "notice", tone)
        self.msg.show()

    def start_pairing(self) -> None:
        try:
            url = gs_pairing.normalize_station_url(self.url_edit.text())
            code = gs_pairing.normalize_code(self.code_edit.text())
        except ValueError as e:
            self._show(str(e), "warn")
            return
        self.url_edit.setText(url)
        self.code_edit.setText(code)
        tls = gs_link.TlsOptions(insecure=self.insecure_box.isChecked(), ca_file=self.ca_file)
        name = self.name_edit.text().strip() or gs_pairing.default_device_name()
        device_id = self.store.device_id()
        use_https = self.https_box.isChecked()
        self.pair_btn.setEnabled(False)
        self._show(f"Pairing with {url}…", "info")

        def work() -> None:
            try:
                res = gs_pairing.claim(url, code, device_name=name, device_id=device_id, tls=tls,
                                       use_https_after=use_https)
            except gs_pairing.PairingError as e:
                res = e
            except Exception as e:  # never leave the dialog hanging
                res = gs_pairing.PairingError("http", f"{type(e).__name__}: {e}")
            self._call.done.emit(res)

        threading.Thread(target=work, daemon=True, name="gs-pair").start()

    def _on_done(self, res) -> None:
        self.pair_btn.setEnabled(True)
        if isinstance(res, gs_pairing.PairingError):
            self._show(f"Not paired: {res}", "warn" if res.code in ("invalid", "rate_limited", "input") else "danger")
            return
        try:
            self.store.save(res)
        except OSError as e:
            self._show(f"Paired, but the pairing could not be saved: {e}", "danger")
            return
        self.result_pairing = res
        self.accept()


class GsSection:
    """Paired station, token expiry, certificate handling, Pair / Re-pair /
    Forget, and the link status."""

    def __init__(self, worker, confirm: Callable[[str, str], bool],
                 may: Callable[[str], bool] = lambda action: True) -> None:
        self.worker = worker
        self._may = may                  # asks first while the station uses this HTFP
        self.setup: Optional[gs_pairing.GsSetup] = getattr(worker, "gs_setup", None)
        self._confirm = confirm
        self.frame = card()
        lay = QtWidgets.QVBoxLayout(self.frame)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)
        head = QtWidgets.QHBoxLayout()
        head.addWidget(label("Ground station", "heading"))
        head.addStretch(1)
        self.badge = label("OFF", badge="muted")
        head.addWidget(self.badge)
        lay.addLayout(head)
        self.station_lbl = label("", "secondary")
        self.station_lbl.setWordWrap(True)
        self.station_lbl.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.station_lbl)
        self.expiry_lbl = label("", notice="info")
        lay.addWidget(self.expiry_lbl)
        self.cert_lbl = label("", "muted")
        self.cert_lbl.setWordWrap(True)
        lay.addWidget(self.cert_lbl)
        self.insecure_box = QtWidgets.QCheckBox("Ignore station certificate (insecure)")
        self.insecure_box.setToolTip("https only: accept any certificate. Anyone on the network could then "
                                     "read the token and the data. Prefer pairing, which pins the certificate.")
        self.insecure_box.toggled.connect(self._on_insecure)
        lay.addWidget(self.insecure_box)
        self.insecure_warn = label("The station's certificate is NOT checked: the link and its token are "
                                   "not protected from someone in between.", notice="danger")
        lay.addWidget(self.insecure_warn)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.pair_btn = button("Pair with station…", "accent")
        self.pair_btn.clicked.connect(self.open_pair_dialog)
        self.forget_btn = button("Forget", "error")
        self.forget_btn.clicked.connect(self.forget)
        row.addWidget(self.pair_btn, 1)
        row.addWidget(self.forget_btn)
        lay.addLayout(row)
        self.status_lbl = label("", "muted")
        self.status_lbl.setWordWrap(True)
        lay.addWidget(self.status_lbl)
        note = label("Data only: the station records this HTFP's samples and launch files; it never "
                     "commands the HTFP.", "muted")
        note.setWordWrap(True)
        lay.addWidget(note)
        self.dialog: Optional[PairDialog] = None
        self.refresh()
        self._timer = QtCore.QTimer(self.frame)       # the expiry text counts down
        self._timer.setInterval(60_000)
        self._timer.timeout.connect(self.refresh)
        self._timer.start()

    # -- state ----------------------------------------------------------
    def refresh(self) -> None:
        s = self.setup
        store = s.store if s is not None else None
        p = s.pairing() if s is not None else None
        cfg = s.config() if s is not None else None
        self.pair_btn.setEnabled(store is not None)
        self.pair_btn.setText("Re-pair…" if p else "Pair with station…")
        self.forget_btn.setVisible(p is not None)
        if store is None:
            self.pair_btn.setToolTip("Started without a pairing store")
        if p is not None:
            using = cfg is not None and gs_pairing.same_station(cfg.url, p.url)
            self.station_lbl.setText(f"Paired: {p.station_name or p.station_id or 'station'}\n{p.url}"
                                     + ("" if using else f"\n(not used: --gs is {cfg.url if cfg else 'off'})"))
            self.expiry_lbl.setText(p.expiry_text().capitalize())
            set_prop(self.expiry_lbl, "notice", "danger" if p.expired() else "warn" if p.expiring_soon() else "ok")
            self.expiry_lbl.show()
        else:
            if cfg is not None:
                self.station_lbl.setText(f"{cfg.url}\n({s.token_source()}; not paired)")
            else:
                self.station_lbl.setText("Not connected to a ground station. Pair to stream live data "
                                         "and upload launch files.")
            self.expiry_lbl.hide()
        https = cfg is not None and cfg.url.lower().startswith("https:")
        self.insecure_box.blockSignals(True)
        self.insecure_box.setChecked(bool(s and s.insecure))
        self.insecure_box.setEnabled(bool(s and store is not None and not s.insecure_cli))
        if s is not None and s.insecure_cli:
            self.insecure_box.setToolTip("Set by --gs-insecure-tls")
        self.insecure_box.blockSignals(False)
        self.insecure_warn.setVisible(bool(s and s.insecure))
        if cfg is None:
            self.cert_lbl.setText("")
        elif not https:
            self.cert_lbl.setText("Certificate: plain http (no TLS)"
                                  + (f"; the station's certificate {gs_link.short_fingerprint(p.tls_cert_sha256)} "
                                     "is pinned for https" if p and p.tls_cert_sha256 else ""))
        else:
            self.cert_lbl.setText(f"Certificate: {cfg.tls.describe()}")
        if cfg is None:
            self._badge("OFF", "muted")

    def _badge(self, text: str, tone: str) -> None:
        self.badge.setText(text)
        set_prop(self.badge, "badge", tone)

    def on_status(self, st: dict) -> None:
        text = st.get("label", "")
        self.status_lbl.setText(f"Link: {text}")
        if self.setup is None or self.setup.config() is None:
            self._badge("OFF", "muted")
        elif st.get("ok") and str(text).startswith("streaming"):
            self._badge("STREAMING", "ok")
        elif st.get("ok"):
            self._badge("CONNECTED", "info")
        else:
            self._badge("NO LINK", "danger")

    # -- actions --------------------------------------------------------
    def _apply(self) -> None:
        self.refresh()
        if hasattr(self.worker, "reload_gs"):
            self.worker.reload_gs()

    def _on_insecure(self, on: bool) -> None:
        s = self.setup
        if s is None or s.store is None:
            return
        if not self._may("Change the certificate check") or on and not self._confirm("Ignore station certificate",
                                    "The station's https certificate will not be checked: someone on the network "
                                    "could read the upload token and the data, or pose as the station.\n\n"
                                    "Pairing over http://<station>:3000 pins the certificate instead. Continue?"):
            self.insecure_box.blockSignals(True)
            self.insecure_box.setChecked(not on)
            self.insecure_box.blockSignals(False)
            return
        s.store.tls_insecure = on
        self._apply()

    def open_pair_dialog(self) -> Optional[PairDialog]:
        s = self.setup
        if s is None or s.store is None or not self._may("Pair again"):
            return None
        p = s.pairing()
        url = s.url_arg or (p.url if p else "")
        if p and url == p.url and p.http_port and url.lower().startswith("https:"):
            # Re-pair over the station's http port: the certificate may have changed.
            import urllib.parse
            host = urllib.parse.urlsplit(url).hostname or ""
            url = f"http://{host}:{p.http_port}"
        self.dialog = PairDialog(s.store, url=url, ca_file=s.ca_file, parent=self.frame.window())
        self.dialog.accepted.connect(self._apply)
        self.dialog.open()
        return self.dialog

    def forget(self) -> None:
        s = self.setup
        if s is None or s.store is None or s.pairing() is None or not self._may("Forget the station"):
            return
        if not self._confirm("Forget ground station", "Forget this station's pairing and its upload token? "
                                                       "Live streaming and launch-file uploads stop until you pair "
                                                       "again."):
            return
        s.store.forget()
        self._apply()
