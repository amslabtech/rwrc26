"""matplotlib (Qt5Agg) window of the topomap editor.

Every operation has a button and a key:
  <- / ->            cursor -1 / +1 frame       shift+<- / shift+->  -10 / +10 frames
  up / down          select previous / next node
  m move   a add   x delete   u undo   r redo   s save   q quit
  click on the map:  a node selects it, elsewhere puts the cursor on the nearest frame
  click on the time bar: puts the cursor on that time
"""
from dataclasses import replace
from functools import lru_cache
import json
import math
import sys
import time

import cv2
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.widgets import Button, TextBox
import numpy as np

from .model import EditError
from .storage import NODE_FILE, SaveCancelled, new_map_meta

HEADING_LEN = 1.0     # m, node heading ticks on the map
LABEL_LIMIT = 80      # node ids are drawn when at most this many nodes are in view
DISPLAY_WIDTH = 480   # px, images are scaled down for display only
REFRESH_DELAY_MS = 30 # key auto-repeat within this time is drawn once

FREE_KEYMAPS = ('keymap.save', 'keymap.quit', 'keymap.quit_all', 'keymap.back',
                'keymap.forward', 'keymap.home', 'keymap.xscale', 'keymap.yscale',
                'keymap.all_axes', 'keymap.fullscreen', 'keymap.grid', 'keymap.grid_minor')


def log(message):
    print('[topomap editor] %s' % message, file=sys.stderr, flush=True)


def _raise_later(widget):
    """Bring a modal dialog to the front once it is shown (it can open behind the window)."""
    QtCore, _ = _qt()
    QtCore.QTimer.singleShot(0, lambda: (widget.raise_(), widget.activateWindow()))


def _qt():
    from PyQt5 import QtCore, QtWidgets  # noqa: PLC0415
    return QtCore, QtWidgets


class EditorWindow:
    def __init__(self, model, source, store, autosave, meta, params, odom_topic, explicit_max_gap):
        self.model, self.source, self.store, self.autosave = model, source, store, autosave
        self.table = model.table
        self.meta = meta                      # top-level json of the map on disk (None: new map)
        self.params = params
        self.odom_topic = odom_topic
        self.explicit_max_gap = explicit_max_gap
        self.pending_action = 'edit'          # 'generate' until a generated map is saved
        self.t0 = int(self.table.stamps[0])
        self.times = (self.table.stamps - self.t0) / 1e9
        self.sel = 0 if len(model) else None
        self.cursor = model.frames[0] if len(model) else 0
        self._image = lru_cache(maxsize=128)(self._load_image)
        self._labels = []
        self._span = None
        self._reduce = None
        self._refresh_pending = False
        self.closing = False
        self._status = ('', 'black')
        for key in FREE_KEYMAPS:
            if key in plt.rcParams:
                plt.rcParams[key] = []
        self._build()

    # ------------------------------------------------------------------ layout
    def _build(self):
        self.fig = plt.figure(figsize=(17, 9.5))
        try:
            self.fig.canvas.set_window_title('topomap editor: %s' % self.store.map_dir.name)
        except AttributeError:
            pass
        ax = self.ax_map = self.fig.add_axes([0.035, 0.34, 0.43, 0.64])
        p = self.table.poses
        ax.plot(p[:, 0], p[:, 1], '-', color='0.75', lw=1, zorder=1)
        ax.set_aspect('equal', adjustable='datalim')
        ax.set_xlabel('x [m] (%s)' % self.table.frame_id)
        ax.grid(True, lw=0.3)
        self.a_range, = ax.plot([], [], '-', color='tab:orange', lw=3, alpha=0.35, zorder=2)
        self.a_edges, = ax.plot([], [], '-', color='tab:blue', lw=1, zorder=3)
        self.a_bad = LineCollection([], colors='red', linewidths=3, zorder=4)
        ax.add_collection(self.a_bad)
        self.a_head = LineCollection([], colors='tab:blue', linewidths=1, zorder=3)
        ax.add_collection(self.a_head)
        self.a_nodes, = ax.plot([], [], 'o', color='tab:blue', ms=4, zorder=5)
        self.a_prev, = ax.plot([], [], 'o', mfc='none', mec='tab:green', mew=2, ms=11, zorder=6)
        self.a_next, = ax.plot([], [], 'o', mfc='none', mec='tab:purple', mew=2, ms=11, zorder=6)
        self.a_sel, = ax.plot([], [], 'o', mfc='none', mec='red', mew=2.5, ms=13, zorder=7)
        self.a_cur, = ax.plot([], [], 'x', color='tab:orange', mew=3, ms=12, zorder=8)
        self.a_cur_head, = ax.plot([], [], '-', color='tab:orange', lw=2.5, zorder=8)
        ax.callbacks.connect('xlim_changed', lambda _: self._update_labels())
        ax.callbacks.connect('ylim_changed', lambda _: self._update_labels())

        self.ax_img = {}
        for key, rect in (('prev', [0.49, 0.685, 0.24, 0.29]), ('next', [0.745, 0.685, 0.24, 0.29]),
                          ('sel', [0.49, 0.37, 0.24, 0.29]), ('cur', [0.745, 0.37, 0.24, 0.29])):
            a = self.fig.add_axes(rect)
            a.set_xticks([])
            a.set_yticks([])
            self.ax_img[key] = [a, None]

        ax_t = self.ax_time = self.fig.add_axes([0.035, 0.2, 0.95, 0.04])
        ax_t.set_xlim(0, float(self.times[-1]))
        ax_t.set_ylim(0, 1)
        ax_t.set_yticks([])
        ax_t.set_xlabel('bag time [s] (click to move the cursor)', labelpad=1)
        self.t_nodes, = ax_t.plot([], [], '|', color='tab:blue', ms=18, mew=1)
        self.t_sel = ax_t.axvline(0, color='red', lw=2)
        self.t_cur = ax_t.axvline(0, color='tab:orange', lw=2)

        self.info = self.fig.text(0.49, 0.345, '', family='monospace', fontsize=9, va='top')

        self.buttons = []
        specs = [('<< 10', lambda: self.step(-10)), ('< 1', lambda: self.step(-1)),
                 ('1 >', lambda: self.step(1)), ('10 >>', lambda: self.step(10)),
                 ('Prev node', lambda: self.select_rel(-1)), ('Next node', lambda: self.select_rel(1)),
                 ('Move (m)', self.op_move), ('Add (a)', self.op_add), ('Delete (x)', self.op_delete),
                 ('Undo (u)', self.op_undo), ('Redo (r)', self.op_redo),
                 ('Save (s)', self.op_save), ('Quit (q)', self.op_quit)]
        w = 0.95 / len(specs)
        for k, (label, fn) in enumerate(specs):
            b = Button(self.fig.add_axes([0.035 + k * w, 0.1, w - 0.004, 0.05]), label)
            b.on_clicked(lambda _e, fn=fn: fn())
            self.buttons.append(b)

        self.boxes = {}
        fields = [('straight_distance', 'straight [m]'), ('turn_distance', 'turn [m]'),
                  ('yaw_threshold', 'yaw [rad]'), ('min_distance', 'min [m]')]
        for k, (name, label) in enumerate(fields):
            box = TextBox(self.fig.add_axes([0.095 + k * 0.115, 0.035, 0.05, 0.045]), label,
                          initial=repr(getattr(self.params, name)))
            self.boxes[name] = box
        self.b_gen = Button(self.fig.add_axes([0.56, 0.035, 0.08, 0.045]), 'Generate')
        self.b_gen.on_clicked(lambda _e: self.op_generate())
        self.status = self.fig.text(0.655, 0.058, '', fontsize=10, va='center')

        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.fig.canvas.mpl_connect('button_press_event', self.on_click)
        self._install_close_filter()
        self._fit_view()
        self.refresh()

    def _fit_view(self):
        p = self.table.poses
        pad = 5.0
        self.ax_map.set_xlim(p[:, 0].min() - pad, p[:, 0].max() + pad)
        self.ax_map.set_ylim(p[:, 1].min() - pad, p[:, 1].max() + pad)

    def _install_close_filter(self):
        self.window = getattr(self.fig.canvas.manager, 'window', None)
        if self.window is None:
            return
        QtCore, _ = _qt()
        editor = self

        class CloseFilter(QtCore.QObject):
            def eventFilter(self, obj, event):  # noqa: N802 (Qt API)
                if event.type() != QtCore.QEvent.Close or editor.closing:
                    return False
                if not editor.confirm_close():
                    log('quit cancelled')
                    event.ignore()
                    return True
                editor.closing = True  # no redraws from pending timers after this
                log('closing the window')
                return False

        self._close_filter = CloseFilter()
        self.window.installEventFilter(self._close_filter)

    # ------------------------------------------------------------------ dialogs
    def ask(self, title, text):
        _, QtWidgets = _qt()
        box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Question, title, text,
                                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, self.window)
        box.setDefaultButton(QtWidgets.QMessageBox.No)
        _raise_later(box)
        return box.exec_() == QtWidgets.QMessageBox.Yes

    def error(self, title, text):
        _, QtWidgets = _qt()
        box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Critical, title, text,
                                    QtWidgets.QMessageBox.Ok, self.window)
        _raise_later(box)
        box.exec_()

    def confirm_close(self):
        if not self.model.dirty and self.pending_action == 'edit':
            return True
        _, QtWidgets = _qt()
        box = QtWidgets.QMessageBox(self.window)
        box.setIcon(QtWidgets.QMessageBox.Warning)
        box.setWindowTitle('Unsaved changes')
        box.setText('%s has unsaved changes.' % self.store.map_dir.name)
        save = box.addButton('Save and quit', QtWidgets.QMessageBox.AcceptRole)
        discard = box.addButton('Quit without saving', QtWidgets.QMessageBox.DestructiveRole)
        cancel = box.addButton('Cancel', QtWidgets.QMessageBox.RejectRole)
        box.setDefaultButton(cancel)
        log('unsaved changes: asking Save / Quit without saving / Cancel')
        _raise_later(box)
        box.exec_()
        if box.clickedButton() is save:
            return self.op_save()
        if box.clickedButton() is discard:
            self.autosave.clear()
            return True
        return False

    def offer_restore(self):
        data = self.autosave.pending(self.model)
        if data is None:
            return
        if self.ask('Restore unsaved edits',
                    'Unsaved edits of %s from %s were found (%d nodes).\nRestore them?'
                    % (self.store.map_dir.name, data['time'], len(data['nodes']))):
            try:
                self.model.restore(data['nodes'])
            except EditError as e:
                self.error('Restore failed', str(e))
                return
            self.sel = 0 if len(self.model) else None
            self.cursor = self.model.frames[0] if len(self.model) else 0
            self.set_status('restored %d autosaved nodes (not saved yet)' % len(self.model), 'blue')
            self.refresh()
        else:
            self.autosave.clear()

    # ------------------------------------------------------------------ events
    def on_key(self, ev):
        if any(b.capturekeystrokes for b in self.boxes.values()):
            return
        actions = {'left': lambda: self.step(-1), 'right': lambda: self.step(1),
                   'shift+left': lambda: self.step(-10), 'shift+right': lambda: self.step(10),
                   'up': lambda: self.select_rel(-1), 'down': lambda: self.select_rel(1),
                   'm': self.op_move, 'a': self.op_add, 'x': self.op_delete,
                   'u': self.op_undo, 'r': self.op_redo, 's': self.op_save, 'q': self.op_quit}
        fn = actions.get(ev.key)
        if fn is not None:
            fn()

    def on_click(self, ev):
        if ev.button != 1 or ev.inaxes is None or ev.xdata is None:
            return
        toolbar = getattr(self.fig.canvas.manager, 'toolbar', None)
        if toolbar is not None and getattr(toolbar, 'mode', ''):
            return  # pan/zoom is active
        if ev.inaxes is self.ax_time:
            self.cursor = self.table.nearest_time(self.t0 + int(ev.xdata * 1e9))
            self.refresh()
        elif ev.inaxes is self.ax_map:
            if len(self.model):
                xy = np.array([p[:2] for p in self.model.poses()])
                pix = self.ax_map.transData.transform(xy)
                d = np.hypot(pix[:, 0] - ev.x, pix[:, 1] - ev.y)
                k = int(np.argmin(d))
                if d[k] <= 8:
                    self.select(k)
                    return
            p = self.table.poses
            d = np.hypot(p[:, 0] - ev.xdata, p[:, 1] - ev.ydata)
            near = np.flatnonzero(d <= d.min() + 0.5)  # revisited places: prefer near the cursor
            self.cursor = int(near[np.argmin(np.abs(near - self.cursor))])
            self.refresh()

    # ------------------------------------------------------------------ actions
    def set_status(self, text, color='black'):
        self._status = (text, color)

    def request_refresh(self):
        """Coalesce bursts (key auto-repeat) into one redraw."""
        if self.window is None:
            self.refresh()
            return
        if not self._refresh_pending:
            self._refresh_pending = True
            QtCore, _ = _qt()
            QtCore.QTimer.singleShot(REFRESH_DELAY_MS, self._deferred_refresh)

    def _deferred_refresh(self):
        self._refresh_pending = False
        if not self.closing:
            self.refresh()

    def step(self, n):
        self.cursor = int(np.clip(self.cursor + n, 0, len(self.table) - 1))
        self.request_refresh()

    def select(self, k):
        if not len(self.model):
            return
        self.sel = int(np.clip(k, 0, len(self.model) - 1))
        self.cursor = self.model.frames[self.sel]
        self.request_refresh()

    def select_rel(self, n):
        if self.sel is not None:
            self.select(self.sel + n)

    def _edit(self, fn, message):
        try:
            result = fn()
        except EditError as e:
            self.set_status(str(e), 'red')
            self.refresh()
            return
        self.autosave.write(self.model)
        self.set_status(message(result) if callable(message) else message, 'black')
        self.refresh()

    def op_move(self):
        i = self.sel
        self._edit(lambda: self.model.move(-1 if i is None else i, self.cursor), 'moved node %s' % i)

    def op_add(self):
        def add():
            self.sel = self.model.add(self.cursor)
            return self.sel
        self._edit(add, lambda k: 'added node %d' % k)

    def op_delete(self):
        i = self.sel

        def delete():
            self.model.delete(-1 if i is None else i)
            self.select(min(i, len(self.model) - 1))
        self._edit(delete, 'deleted node %s' % i)

    def _clip_sel(self):
        if not len(self.model):
            self.sel = None
        elif self.sel is None:
            self.sel = 0
        else:
            self.sel = min(self.sel, len(self.model) - 1)

    def op_undo(self):
        self._edit(lambda: (self.model.undo(), self._clip_sel()), 'undo')

    def op_redo(self):
        self._edit(lambda: (self.model.redo(), self._clip_sel()), 'redo')

    def op_quit(self):
        log('quit requested')
        if self.window is not None:
            # Close after this matplotlib event handler has returned, never from inside it.
            _qt()[0].QTimer.singleShot(0, self.window.close)  # goes through confirm_close()
        else:
            plt.close(self.fig)

    def read_params(self):
        values = {}
        for name, box in self.boxes.items():
            try:
                v = float(box.text)
            except ValueError:
                v = float('nan')
            if not math.isfinite(v) or v <= 0:
                raise EditError('%s must be a positive number' % name)
            values[name] = v
        return replace(self.params, max_node_distance=self.explicit_max_gap, **values)

    def op_generate(self):
        try:
            params = self.read_params()
        except EditError as e:
            self.set_status(str(e), 'red')
            self.refresh()
            return
        if len(self.model) and not self.ask(
                'Regenerate', 'Regenerate %s with straight=%g turn=%g yaw=%g min=%g?\n'
                'All current nodes and edits are replaced; the current map on disk is moved '
                'to the backup directory.' % (self.store.map_dir.name, params.straight_distance,
                                              params.turn_distance, params.yaw_threshold,
                                              params.min_distance)):
            return
        self.params = params
        dialog = self._progress_dialog('Generating %s' % self.store.map_dir.name)
        if dialog is not None:
            dialog.setLabelText('selecting nodes from %d frames ...' % len(self.table))
            _qt()[1].QApplication.processEvents()
        self.model.generate(params)
        if self.meta is None:
            self.meta = new_map_meta(params, self.odom_topic, self.source.recorded_image_topic(),
                                     self.table)
        self.pending_action = 'generate'
        self.sel = 0 if len(self.model) else None
        self.cursor = self.model.frames[0] if len(self.model) else 0
        self.op_save(dialog)

    def _progress_dialog(self, title):
        if self.window is None:
            return None
        QtCore, QtWidgets = _qt()
        dialog = QtWidgets.QProgressDialog(title, 'Cancel', 0, 0, self.window)
        dialog.setWindowTitle(title)
        dialog.setWindowModality(QtCore.Qt.WindowModal)
        dialog.setMinimumDuration(0)
        dialog.setAutoClose(False)
        dialog.setAutoReset(False)
        dialog.setMinimumWidth(420)
        dialog.show()
        QtWidgets.QApplication.processEvents()
        return dialog

    def op_save(self, dialog=None):
        if not self.model.dirty and self.pending_action == 'edit':
            self.set_status('no changes to save')
            self.refresh()
            return True
        if self.meta is None:  # nodes added by hand to a new map
            self.meta = new_map_meta(self.params, self.odom_topic,
                                     self.source.recorded_image_topic(), self.table)
        warnings = self.model.warnings(self.params)
        if warnings and self.pending_action == 'edit' and not self.ask(
                'Save with warnings', '%d warning(s):\n%s%s\n\nSave anyway?' % (
                    len(warnings), '\n'.join(w for _, w in warnings[:12]),
                    '\n...' if len(warnings) > 12 else '')):
            return False
        if dialog is None:
            dialog = self._progress_dialog('Saving %s' % self.store.map_dir.name)
        start = time.monotonic()

        def progress(done, total):
            if dialog is None:
                return True
            dialog.setMaximum(max(total, 1))
            dialog.setValue(done)
            dialog.setLabelText('%s: writing %d new image(s) from the bag\n%d / %d   (%.0f s)' % (
                self.store.map_dir.name, total, done, total, time.monotonic() - start))
            _qt()[1].QApplication.processEvents()
            return not dialog.wasCanceled()

        try:
            backup, notes = self.store.save(self.model, self.source, self.meta, self.params,
                                            self.pending_action, progress)
        except SaveCancelled:
            self.set_status('save cancelled: nothing was written, edits are kept', 'red')
            self.refresh()
            return False
        except Exception as e:  # noqa: BLE001  keep the window and the edits alive
            if dialog is not None:
                dialog.close()
                dialog = None
            self.error('Save failed', '%s: %s' % (type(e).__name__, e))
            return False
        finally:
            if dialog is not None:
                dialog.close()
        data = json.loads((self.store.map_dir / NODE_FILE).read_text(encoding='utf-8'))
        self.model.mark_saved(data['nodes'])
        self.meta = {k: v for k, v in data.items()}
        self.autosave.clear()
        action, self.pending_action = self.pending_action, 'edit'
        msg = '%s: saved %d nodes to %s (%.0f s)' % (action, len(self.model), self.store.map_dir,
                                                     time.monotonic() - start)
        if backup is not None:
            msg += '\nprevious version -> %s' % backup.name
        if warnings:
            msg += '\n%d warning(s) (see the info panel)' % len(warnings)
        if notes:
            msg += '\n' + '; '.join(notes)
        self.set_status(msg, 'darkgreen')
        self.refresh()
        return True

    # ------------------------------------------------------------------ drawing
    def _load_image(self, frame):
        msg = self.source.load(frame)
        if self._reduce is None:  # largest JPEG reduction that stays >= DISPLAY_WIDTH
            w = self.source.decode(msg).shape[1]
            self._reduce = max(r for r in (1, 2, 4, 8) if w // r >= DISPLAY_WIDTH or r == 1)
        img = self.source.decode(msg, self._reduce)
        h, w = img.shape[:2]
        if w > DISPLAY_WIDTH:
            img = cv2.resize(img, (DISPLAY_WIDTH, int(round(h * DISPLAY_WIDTH / w))),
                             interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

    def _show(self, key, frame, title, color):
        ax, art = self.ax_img[key]
        ax.set_title(title, fontsize=9, color=color)
        if frame is None:
            if art is not None:
                art.set_visible(False)
            return
        try:
            img = self._image(int(frame))
        except Exception as e:  # noqa: BLE001
            ax.set_title('%s\n(image error: %s)' % (title, e), fontsize=8, color='red')
            return
        if art is None or art.get_array().shape != img.shape:
            if art is not None:
                art.remove()
            art = ax.imshow(img)
            self.ax_img[key][1] = art
        else:
            art.set_data(img)
        art.set_visible(True)

    def _update_labels(self):
        for t in self._labels:
            t.remove()
        self._labels = []
        if not len(self.model):
            return
        xy = np.array([p[:2] for p in self.model.poses()])
        (x0, x1), (y0, y1) = self.ax_map.get_xlim(), self.ax_map.get_ylim()
        inside = np.flatnonzero((xy[:, 0] >= x0) & (xy[:, 0] <= x1) &
                                (xy[:, 1] >= y0) & (xy[:, 1] <= y1))
        if len(inside) > LABEL_LIMIT:
            return
        for k in inside:
            self._labels.append(self.ax_map.annotate(
                str(k), xy[k], xytext=(4, 4), textcoords='offset points', fontsize=7,
                color='red' if k == self.sel else 'navy', zorder=9))

    def _rel(self, a, b):
        from placenav.topomap_odometry import relative_pose  # noqa: PLC0415
        dx, dy, dyaw = relative_pose(a, b)
        return '%6.2f m  dyaw %+6.1f deg' % (math.hypot(dx, dy), math.degrees(dyaw))

    def refresh(self):
        m, t = self.model, self.table
        poses = m.poses()
        xy = np.array([p[:2] for p in poses]) if poses else np.zeros((0, 2))
        self.a_nodes.set_data(xy[:, 0], xy[:, 1])
        self.a_edges.set_data(xy[:, 0], xy[:, 1])
        self.a_head.set_segments([[(x, y), (x + HEADING_LEN * math.cos(yaw), y + HEADING_LEN * math.sin(yaw))]
                                  for x, y, yaw in poses])
        warnings = m.warnings(self.params)
        self.a_bad.set_segments([[xy[k], xy[k + 1]] for k, _ in warnings])
        frames = m.frames
        sel = self.sel if self.sel is not None and self.sel < len(m) else None

        def mark(art, k):
            art.set_data(([xy[k, 0]], [xy[k, 1]]) if k is not None and 0 <= k < len(m) else ([], []))
        mark(self.a_sel, sel)
        mark(self.a_prev, None if sel is None else sel - 1)
        mark(self.a_next, None if sel is None else sel + 1)
        cx, cy, cyaw = t.pose(self.cursor)
        self.a_cur.set_data([cx], [cy])
        self.a_cur_head.set_data([cx, cx + 1.5 * HEADING_LEN * math.cos(cyaw)],
                                 [cy, cy + 1.5 * HEADING_LEN * math.sin(cyaw)])
        if self._span is not None:
            self._span.remove()
            self._span = None
        self._reduce = None
        self._refresh_pending = False
        self.closing = False
        if sel is not None:  # where the selected node can be moved to
            lo = frames[sel - 1] + 1 if sel > 0 else 0
            hi = frames[sel + 1] if sel + 1 < len(m) else len(t)
            self.a_range.set_data(t.poses[lo:hi, 0], t.poses[lo:hi, 1])
            self._span = self.ax_time.axvspan(self.times[lo], self.times[hi - 1], color='tab:orange',
                                              alpha=0.25)
            self.t_sel.set_xdata([self.times[frames[sel]]] * 2)
            self.t_sel.set_visible(True)
        else:
            self.a_range.set_data([], [])
            self.t_sel.set_visible(False)
        self.t_nodes.set_data(self.times[frames] if frames else [], [0.5] * len(frames))
        self.t_cur.set_xdata([self.times[self.cursor]] * 2)

        get = lambda k: frames[k] if k is not None and 0 <= k < len(m) else None  # noqa: E731
        def node_title(label, k):
            if k is None or not 0 <= k < len(m):
                return '%s -' % label
            return '%s %d  t=%.1f s' % (label, k, self.times[frames[k]])
        self._show('prev', get(None if sel is None else sel - 1),
                   node_title('previous node', None if sel is None else sel - 1), 'tab:green')
        self._show('next', get(None if sel is None else sel + 1),
                   node_title('next node', None if sel is None else sel + 1), 'tab:purple')
        self._show('sel', get(sel), node_title('selected node', sel), 'red')
        on_node = self.cursor in frames
        self._show('cur', self.cursor, 'cursor frame %d  t=%.1f s%s' % (
            self.cursor, self.times[self.cursor], '  (= node %d)' % frames.index(self.cursor)
            if on_node else ''), 'tab:orange')

        lines = ['nodes %d%s   frames %d   map %s' % (
            len(m), '  [UNSAVED]' if m.dirty or self.pending_action == 'generate' else '', len(t),
            self.store.map_dir.name)]
        if sel is not None:
            lines.append('selected %-4d t=%7.1f s  x=%8.2f y=%8.2f yaw=%+6.1f deg' % (
                sel, self.times[frames[sel]], poses[sel][0], poses[sel][1], math.degrees(poses[sel][2])))
            if sel > 0:
                lines.append('  from prev %-4d %s' % (sel - 1, self._rel(poses[sel - 1], poses[sel])))
            if sel + 1 < len(m):
                lines.append('  to next   %-4d %s' % (sel + 1, self._rel(poses[sel], poses[sel + 1])))
            lines.append('cursor: from selected %s' % self._rel(poses[sel], t.pose(self.cursor)))
        if warnings:
            lines.append('warnings %d: %s%s' % (len(warnings), '; '.join(w for _, w in warnings[:2]),
                                                 ' ...' if len(warnings) > 2 else ''))
        self.info.set_text('\n'.join(lines))
        self.b_gen.label.set_text('Regenerate' if len(m) or self.meta is not None else 'Generate')
        text, color = self._status
        self.status.set_text(text)
        self.status.set_color(color)
        self._update_labels()
        self.fig.canvas.draw_idle()

    def run(self):
        if len(self.model) == 0:
            self.set_status('new map: check the parameters and press Generate', 'blue')
            self.refresh()
        self.offer_restore()
        plt.show()
        log('window closed')
