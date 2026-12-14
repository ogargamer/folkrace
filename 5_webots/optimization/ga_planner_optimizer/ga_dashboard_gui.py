"""
================================================================================
  HEADLESS GENETIC ALGORITHM REAL-TIME DASHBOARD GUI
================================================================================
  Features:
    - Real-time generational monitoring with embedded dark-themed Matplotlib plots
    - Pause / Resume / Stop execution controls
    - Live multi-planner leaderboard & parameter inspector tabs
    - Multi-threaded execution keeping UI smooth and responsive
================================================================================
"""

import os
import sys
import time
import json
import csv
import threading
from typing import Dict, List, Any, Optional

import numpy as np

# Discover controller paths
CURR_DIR = os.path.dirname(os.path.abspath(__file__))
GA_OPTIMIZER_DIR = CURR_DIR
OPTIMIZER_PROJECT_DIR = CURR_DIR
WEBOTS_DIR = os.path.dirname(os.path.dirname(GA_OPTIMIZER_DIR))
MY_PROJECT_DIR = os.path.join(WEBOTS_DIR, "simulation", "my_project")
PLANNERS_DIR = os.path.join(MY_PROJECT_DIR, "controllers", "tof_path_planner")
WORKSPACE_ROOT = os.path.dirname(WEBOTS_DIR)

for p in [
    CURR_DIR,
    GA_OPTIMIZER_DIR,
    PLANNERS_DIR,
    os.path.join(CURR_DIR, "data"),
    WORKSPACE_ROOT,
]:
    if p not in sys.path and os.path.exists(p):
        sys.path.insert(0, p)

from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer
from PyQt5.QtGui import QFont, QColor, QPalette, QIcon
from PyQt5.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QLabel,
    QPushButton,
    QComboBox,
    QSpinBox,
    QDoubleSpinBox,
    QCheckBox,
    QTableWidget,
    QTableWidgetItem,
    QHeaderView,
    QTabWidget,
    QTextEdit,
    QGroupBox,
    QFrame,
    QProgressBar,
    QSplitter,
    QStyledItemDelegate,
)

import matplotlib
matplotlib.use("Qt5Agg")
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from ga_planner_config import (
    NUM_CPU_CORES,
    POPULATION_SIZE,
    NUM_GENERATIONS,
    EVALUATION_DURATION_S,
    ACTIVE_PLANNER,
    ALGORITHM,
    BasePlannerGenome,
    get_genome_class,
    compute_efficiency_multiplier,
    USE_TRACK2,
)
from ga_optimizer import GAController, run_genetic_algorithm, HISTORY_CSV_FILE, BEST_GENOME_FILE, CHECKPOINT_FILE

SL_MPC_DLL_PATH = os.path.join(os.path.dirname(WEBOTS_DIR), "brain", "curvilinear_sl_mpc.dll")
CPP_SL_MPC_AVAILABLE = os.path.exists(SL_MPC_DLL_PATH)

PLANNER_COLORS = {
    "OPTION_2_SL_MPC": "#3B82F6",  # Electric Blue
}


class GAWorkerThread(QThread):
    """Background execution thread running the parallel GA / CMA-ES optimizer."""
    gen_completed = pyqtSignal(int, str, dict, dict, list, float, int, dict)
    status_changed = pyqtSignal(str)
    finished_all = pyqtSignal()

    def __init__(
        self,
        planner_name: str,
        cores: int,
        pop_size: int,
        generations: int,
        duration: float,
        resume: bool,
        preview: bool = False,
        algorithm: str = ALGORITHM,
        use_best_genome: bool = False,
        seed_file: Optional[str] = None,
        use_track2: bool = USE_TRACK2,
    ):
        super().__init__()
        self.planner_name = planner_name
        self.cores = cores
        self.pop_size = pop_size
        self.generations = generations
        self.duration = duration
        self.resume = resume
        self.preview = preview
        self.algorithm = algorithm
        self.use_best_genome = use_best_genome
        self.seed_file = seed_file
        self.use_track2 = use_track2
        self.controller = GAController()
        self.controller.on_generation_done = self._on_gen_done
        self.controller.on_status_change = self._on_status_change

    def _on_gen_done(self, gen: int, planner: str, metrics: dict, genome: dict, fits: list, elapsed: float, crashes: int = 0,
                     search_window: Optional[dict] = None):
        self.gen_completed.emit(gen, planner, metrics, genome, fits, elapsed, crashes, search_window or {})

    def _on_status_change(self, status: str):
        self.status_changed.emit(status)

    def run(self):
        try:
            self.status_changed.emit("RUNNING")
            run_genetic_algorithm(
                planner_name=self.planner_name,
                num_cores=self.cores,
                pop_size=self.pop_size,
                num_generations=self.generations,
                eval_duration_s=self.duration,
                resume=self.resume,
                preview_rendered=self.preview,
                controller=self.controller,
                algorithm=self.algorithm,
                use_best_genome=self.use_best_genome,
                seed_genome_file=self.seed_file,
                use_track2=self.use_track2,
            )
            if self.controller.abort_requested:
                self.status_changed.emit("ABORTED")
            elif self.controller.stop_requested:
                self.status_changed.emit("STOPPED & SAVED")
            else:
                self.status_changed.emit("COMPLETED")
        except Exception as e:
            if self.controller and self.controller.abort_requested:
                self.status_changed.emit("ABORTED")
            else:
                print(f"[Worker Thread Error] {e}", flush=True)
                self.status_changed.emit(f"ERROR: {str(e)[:30]}")
        finally:
            self.finished_all.emit()

    def pause(self):
        self.controller.pause()

    def resume_opt(self):
        self.controller.resume()

    def stop_and_save(self):
        self.controller.stop_and_save()

    def abort(self):
        self.controller.abort()

    def stop(self):
        self.controller.stop_and_save()


TREND_GENS = 10      # generations averaged in the progress line
AT_LIMIT_SHARE = 0.03  # a window centre this near to the end of its allowed range is marked


def _lap_length_m() -> Optional[float]:
    try:
        with open(os.path.join(CURR_DIR, "data", "track_main_map.json"), "r", encoding="utf-8") as f:
            return float(json.load(f)["lap_m"])
    except (OSError, KeyError, ValueError):
        return None


class MatplotlibCanvas(FigureCanvas):
    """Dark-themed multi-curve real-time Matplotlib canvas."""

    def __init__(self, parent=None, width=9, height=5, dpi=100):
        self.fig = Figure(figsize=(width, height), dpi=dpi, facecolor="#0F172A")
        super().__init__(self.fig)
        self.setParent(parent)

        self.axs = self.fig.subplot_mosaic([["fitness", "fitness", "window"], ["distance", "speed", "crashes"]])
        self.lap_m = _lap_length_m()
        self._setup_dark_axes()
        self.fig.tight_layout(pad=3.0)

    def _setup_dark_axes(self):
        for ax in self.axs.values():
            ax.set_facecolor("#1E293B")
            ax.tick_params(colors="#94A3B8", labelsize=8)
            for spine in ax.spines.values():
                spine.set_color("#334155")
            ax.grid(True, linestyle=":", alpha=0.3, color="#64748B")

    def update_plots(self, data_by_planner: Dict[str, Dict[str, List[Any]]]):
        for ax in self.axs.values():
            ax.clear()
        self._setup_dark_axes()

        for name, title in {
            "fitness": "Score per Generation (average of all candidates shows progress, best is mostly luck)",
            "window": "Search Window Width (% of allowed range)",
            "distance": "Distance of the Best Run (m)",
            "speed": "Speed of the Best Run (m/s)",
            "crashes": "Fatal Failure / Crash Count",
        }.items():
            self.axs[name].set_title(title, color="#F8FAFC", fontsize=9, fontweight="bold")

        if self.lap_m:
            self.axs["distance"].axhline(y=self.lap_m, color="#F59E0B", linestyle="--", alpha=0.7, label=f"1 Lap ({self.lap_m:.1f}m)")
            self.axs["distance"].axhline(y=2 * self.lap_m, color="#EF4444", linestyle=":", alpha=0.7, label=f"2 Laps ({2 * self.lap_m:.1f}m)")

        n_planners = len(data_by_planner)
        for i, (p_name, p_data) in enumerate(data_by_planner.items()):
            c_main = PLANNER_COLORS.get(p_name, "#38BDF8")
            gens = p_data["gen"]
            short_name = p_name.replace("OPTION_", "Opt").replace("_SL_MPC", "-MPC")

            # Every generation drives another race, so the average is also shown over several generations
            mean_fit = p_data["mean_fit"]
            trend = [float(np.mean(mean_fit[max(0, k + 1 - TREND_GENS):k + 1])) for k in range(len(mean_fit))]
            self.axs["fitness"].plot(gens, p_data["best_fit"], "-", color="#94A3B8", label="Best", linewidth=1.0, alpha=0.8)
            self.axs["fitness"].plot(gens, mean_fit, "o", color=c_main, label="Average", markersize=4, alpha=0.6)
            self.axs["fitness"].plot(gens, trend, "-", color="#34D399", label=f"Average of the last {TREND_GENS} generations", linewidth=2.2)

            self.axs["window"].plot(gens, [100.0 * w for w in p_data["width"]], "-o", color=c_main, label=short_name, markersize=4, linewidth=1.8)
            self.axs["distance"].plot(gens, p_data["dist"], "-s", color=c_main, label=short_name, markersize=4, linewidth=1.8)
            self.axs["speed"].plot(gens, p_data["speed"], "-^", color=c_main, label=short_name, markersize=4, linewidth=1.8)

            width = 0.25
            offset = (i - (n_planners - 1) / 2.0) * width
            self.axs["crashes"].bar(np.array(gens) + offset, p_data["crashes"], width=width, color=c_main, alpha=0.8, label=short_name)

        widths = [w for p_data in data_by_planner.values() for w in p_data["width"] if np.isfinite(w)]
        if widths:
            self.axs["window"].set_ylim(0.0, 110.0 * max(widths))
        else:
            self.axs["window"].text(0.5, 0.5, "Not recorded for this run", transform=self.axs["window"].transAxes,
                                    ha="center", va="center", color="#94A3B8", fontsize=9)
        for ax in self.axs.values():
            if ax.has_data():
                ax.legend(facecolor="#0F172A", edgecolor="#334155", labelcolor="#E2E8F0", fontsize=7)

        self.fig.tight_layout(pad=2.2)
        self.draw()


class WindowBarDelegate(QStyledItemDelegate):
    """Draws one gene's search window (bar) and its centre (line) inside the allowed range (full width)."""

    def paint(self, painter, option, index):
        shares = index.data(Qt.UserRole)
        if shares is None:
            return
        left, w, mid = option.rect.left() + 6, option.rect.width() - 12, option.rect.center().y()
        low, centre, high = (left + int(w * s) for s in shares)
        painter.fillRect(left, mid - 3, w, 6, QColor("#334155"))
        painter.fillRect(low, mid - 3, max(2, high - low), 6, QColor("#3B82F6"))
        painter.fillRect(centre - 1, mid - 7, 3, 14, QColor("#F8FAFC"))


class GADashboardGUI(QMainWindow):
    """Main Application Window for Headless GA Path Planner Optimization."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Autonomous ToF Path Planner - Genetic Algorithm Dashboard")
        self.resize(1380, 880)
        self.setMinimumSize(1100, 700)

        self.worker: Optional[GAWorkerThread] = None
        self.data_by_planner: Dict[str, Dict[str, List[Any]]] = {}
        self.champions: Dict[str, Dict[str, Any]] = {}
        self.start_time = 0.0

        self._setup_dark_theme()
        self._init_ui()
        self._load_initial_champion_previews()
        self._load_history_on_startup()

    def _setup_dark_theme(self):
        self.setStyleSheet("""
            QMainWindow {
                background-color: #0F172A;
            }
            QWidget {
                background-color: #0F172A;
                color: #F8FAFC;
                font-family: 'Segoe UI', Arial, sans-serif;
            }
            QGroupBox {
                background-color: #1E293B;
                border: 1px solid #334155;
                border-radius: 8px;
                margin-top: 12px;
                font-weight: bold;
                color: #38BDF8;
                padding-top: 14px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 5px;
            }
            QLabel {
                color: #CBD5E1;
            }
            QPushButton {
                background-color: #334155;
                color: #F8FAFC;
                border: 1px solid #475569;
                border-radius: 6px;
                padding: 6px 14px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #475569;
            }
            QPushButton:pressed {
                background-color: #1E293B;
            }
            QPushButton#btnStart {
                background-color: #059669;
                border-color: #10B981;
            }
            QPushButton#btnStart:hover {
                background-color: #10B981;
            }
            QPushButton#btnPause {
                background-color: #D97706;
                border-color: #F59E0B;
            }
            QPushButton#btnPause:hover {
                background-color: #F59E0B;
            }
            QPushButton#btnResume {
                background-color: #2563EB;
                border-color: #3B82F6;
            }
            QPushButton#btnStop {
                background-color: #D97706;
                border-color: #F59E0B;
            }
            QPushButton#btnStop:hover {
                background-color: #F59E0B;
            }
            QPushButton#btnAbort {
                background-color: #991B1B;
                border-color: #DC2626;
            }
            QPushButton#btnAbort:hover {
                background-color: #DC2626;
            }
            QComboBox, QSpinBox, QDoubleSpinBox {
                background-color: #1E293B;
                border: 1px solid #475569;
                border-radius: 5px;
                padding: 4px 8px;
                color: #F8FAFC;
            }
            QTableWidget {
                background-color: #1E293B;
                border: 1px solid #334155;
                border-radius: 6px;
                gridline-color: #334155;
                color: #E2E8F0;
                selection-background-color: #334155;
            }
            QHeaderView::section {
                background-color: #0F172A;
                color: #38BDF8;
                font-weight: bold;
                border: 1px solid #334155;
                padding: 4px;
            }
            QTabWidget::pane {
                border: 1px solid #334155;
                background-color: #1E293B;
                border-radius: 6px;
            }
            QTabBar::tab {
                background-color: #0F172A;
                color: #94A3B8;
                border: 1px solid #334155;
                padding: 6px 14px;
                margin-right: 2px;
                border-top-left-radius: 5px;
                border-top-right-radius: 5px;
            }
            QTabBar::tab:selected {
                background-color: #1E293B;
                color: #38BDF8;
                font-weight: bold;
            }
            QTextEdit {
                background-color: #0F172A;
                border: 1px solid #334155;
                border-radius: 5px;
                color: #A7F3D0;
                font-family: 'Consolas', monospace;
                font-size: 11px;
            }
            QProgressBar {
                background-color: #1E293B;
                border: 1px solid #334155;
                border-radius: 5px;
                text-align: center;
                color: #F8FAFC;
                font-weight: bold;
            }
            QProgressBar::chunk {
                background-color: #10B981;
                border-radius: 4px;
            }
        """)

    def _init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        root_layout = QVBoxLayout(main_widget)
        root_layout.setContentsMargins(12, 10, 12, 10)
        root_layout.setSpacing(10)

        # ----------------------------------------------------------------------
        # 1. HEADER & TOP CONTROL BAR
        # ----------------------------------------------------------------------
        header_frame = QFrame()
        header_frame.setStyleSheet("background-color: #1E293B; border: 1px solid #334155; border-radius: 8px; padding: 6px;")
        header_layout = QHBoxLayout(header_frame)
        header_layout.setContentsMargins(10, 6, 10, 6)

        # Title & Badge
        title_box = QVBoxLayout()
        title_lbl = QLabel("AUTONOMOUS TOF PATH PLANNER OPTIMIZER")
        title_lbl.setStyleSheet("font-size: 15px; font-weight: bold; color: #38BDF8;")
        sub_lbl = QLabel("Headless Multi-Core Parallel Genetic Algorithm Dashboard")
        sub_lbl.setStyleSheet("font-size: 11px; color: #94A3B8;")
        title_box.addWidget(title_lbl)
        title_box.addWidget(sub_lbl)
        header_layout.addLayout(title_box)

        header_layout.addSpacing(20)

        # Status Pill
        self.status_pill = QLabel(" READY ")
        self.status_pill.setAlignment(Qt.AlignCenter)
        self.status_pill.setStyleSheet("background-color: #334155; color: #94A3B8; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        header_layout.addWidget(self.status_pill)

        # C++ Engine Status Badge
        if CPP_SL_MPC_AVAILABLE:
            self.cpp_badge = QLabel(" C++ SL-MPC ENGINE: ACTIVE (AVX2 + OSQP) ")
            self.cpp_badge.setStyleSheet("background-color: #064E3B; color: #34D399; font-weight: bold; font-size: 11px; border: 1px solid #059669; border-radius: 12px; padding: 4px 10px;")
            self.cpp_badge.setToolTip(f"Native 64-bit DLL Loaded:\n{SL_MPC_DLL_PATH}\nExecution Engine: C++ Curvilinear SL-MPC with OSQP Solver")
        else:
            self.cpp_badge = QLabel(" C++ SL-MPC DLL: NOT FOUND ")
            self.cpp_badge.setStyleSheet("background-color: #451A03; color: #FBBF24; font-weight: bold; font-size: 11px; border: 1px solid #D97706; border-radius: 12px; padding: 4px 10px;")
            self.cpp_badge.setToolTip(f"Missing DLL at {SL_MPC_DLL_PATH}")
        header_layout.addWidget(self.cpp_badge)

        header_layout.addStretch()

        # 1. Planner Target Info
        p_box = QVBoxLayout()
        p_lbl = QLabel("Target Planner:")
        p_lbl.setStyleSheet("font-size: 10px; color: #94A3B8;")
        self.planner_combo = QComboBox()
        self.planner_combo.addItem("Option 2: Curvilinear SL-MPC (C++ OSQP)", "OPTION_2_SL_MPC")
        self.planner_combo.setToolTip("Path planner optimized by the Genetic Algorithm (Curvilinear SL-MPC)")
        p_box.addWidget(p_lbl)
        p_box.addWidget(self.planner_combo)
        header_layout.addLayout(p_box)

        # 2. Optimizer Algorithm Selector (CMA-ES vs Standard GA)
        algo_box = QVBoxLayout()
        algo_lbl = QLabel("Optimizer Engine:")
        algo_lbl.setStyleSheet("font-size: 10px; color: #94A3B8;")
        self.algo_combo = QComboBox()
        self.algo_combo.addItem("CMA-ES (Covariance Matrix Adaptation)", "CMA_ES")
        self.algo_combo.addItem("Standard Genetic Algorithm (GA)", "GA")
        if str(ALGORITHM).upper().startswith("CMA"):
            self.algo_combo.setCurrentIndex(0)
        else:
            self.algo_combo.setCurrentIndex(1)
        self.algo_combo.setToolTip("CMA-ES adapts continuous covariance matrices for sample efficiency; GA uses tournament selection/crossover/mutation.")
        algo_box.addWidget(algo_lbl)
        algo_box.addWidget(self.algo_combo)
        header_layout.addLayout(algo_box)

        # Cores Selector
        cores_box = QVBoxLayout()
        cores_lbl = QLabel("CPU Workers:")
        cores_lbl.setStyleSheet("font-size: 10px; color: #94A3B8;")
        self.cores_spin = QSpinBox()
        self.cores_spin.setRange(1, 32)
        self.cores_spin.setValue(NUM_CPU_CORES)
        cores_box.addWidget(cores_lbl)
        cores_box.addWidget(self.cores_spin)
        header_layout.addLayout(cores_box)

        # Population Size
        pop_box = QVBoxLayout()
        pop_lbl = QLabel("Population:")
        pop_lbl.setStyleSheet("font-size: 10px; color: #94A3B8;")
        self.pop_spin = QSpinBox()
        self.pop_spin.setRange(4, 128)
        self.pop_spin.setValue(POPULATION_SIZE)
        pop_box.addWidget(pop_lbl)
        pop_box.addWidget(self.pop_spin)
        header_layout.addLayout(pop_box)

        # Generations
        gen_box = QVBoxLayout()
        gen_lbl = QLabel("Generations:")
        gen_lbl.setStyleSheet("font-size: 10px; color: #94A3B8;")
        self.gen_spin = QSpinBox()
        self.gen_spin.setRange(1, 9999)
        self.gen_spin.setValue(NUM_GENERATIONS)
        gen_box.addWidget(gen_lbl)
        gen_box.addWidget(self.gen_spin)
        header_layout.addLayout(gen_box)

        # Resume Checkbox
        self.chk_resume = QCheckBox("Resume")
        self.chk_resume.setStyleSheet("color: #CBD5E1; font-weight: bold;")
        header_layout.addWidget(self.chk_resume)

        # Seed from Best Genome Checkbox
        self.chk_seed_best = QCheckBox("Seed Best Genome")
        self.chk_seed_best.setStyleSheet("color: #34D399; font-weight: bold;")
        self.chk_seed_best.setToolTip("Seeds initial population and search distribution from best_planner_genome.json instead of planner defaults.")
        header_layout.addWidget(self.chk_seed_best)

        # 20s Rendered Visual Preview Checkbox
        self.chk_preview = QCheckBox("20s Rendered Preview")
        self.chk_preview.setStyleSheet("color: #38BDF8; font-weight: bold;")
        self.chk_preview.setToolTip("Runs 1 rendered 20-second trial in Webots GUI per planner before parallel headless GA.")
        header_layout.addWidget(self.chk_preview)

        # All training scenarios, or the forward one only
        self.chk_track2 = QCheckBox("All scenarios")
        self.chk_track2.setStyleSheet("color: #F59E0B; font-weight: bold;")
        self.chk_track2.setToolTip("Checked: normal lap, lap the other way round and one oncoming robot. Unchecked: normal lap only.")
        self.chk_track2.setChecked(USE_TRACK2)
        header_layout.addWidget(self.chk_track2)

        header_layout.addSpacing(10)

        # Action Buttons
        self.btn_start = QPushButton("START GA")
        self.btn_start.setObjectName("btnStart")
        self.btn_start.clicked.connect(self.start_ga)

        self.btn_pause = QPushButton("PAUSE")
        self.btn_pause.setObjectName("btnPause")
        self.btn_pause.setEnabled(False)
        self.btn_pause.clicked.connect(self.pause_ga)

        self.btn_resume = QPushButton("RESUME")
        self.btn_resume.setObjectName("btnResume")
        self.btn_resume.setEnabled(False)
        self.btn_resume.clicked.connect(self.resume_ga)

        self.btn_stop = QPushButton("STOP & SAVE")
        self.btn_stop.setObjectName("btnStop")
        self.btn_stop.setToolTip("Finishes current generation/evaluations smoothly, saves checkpoints, and stops.")
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self.stop_ga)

        self.btn_abort = QPushButton("ABORT")
        self.btn_abort.setObjectName("btnAbort")
        self.btn_abort.setToolTip("Immediately halts all processes, kills Webots instances, and does NOT save.")
        self.btn_abort.setEnabled(False)
        self.btn_abort.clicked.connect(self.abort_ga)

        header_layout.addWidget(self.btn_start)
        header_layout.addWidget(self.btn_pause)
        header_layout.addWidget(self.btn_resume)
        header_layout.addWidget(self.btn_stop)
        header_layout.addWidget(self.btn_abort)

        root_layout.addWidget(header_frame)

        # ----------------------------------------------------------------------
        # 2. PROGRESS BAR & STATS ROW
        # ----------------------------------------------------------------------
        progress_layout = QHBoxLayout()
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(0, 100)
        self.progress_bar.setValue(0)
        progress_layout.addWidget(self.progress_bar, stretch=3)

        self.lbl_stats = QLabel("Gen: 0 / 30 | Best Distance: 0.00 m | Best Speed: 0.00 m/s | Elapsed: 0.0s")
        self.lbl_stats.setStyleSheet("font-size: 11px; color: #38BDF8; font-weight: bold;")
        progress_layout.addWidget(self.lbl_stats, stretch=2)

        root_layout.addLayout(progress_layout)

        # ----------------------------------------------------------------------
        # 3. SPLIT MAIN BODY: PLOTS (TOP/LEFT) + TABLE & PARAMS (BOTTOM/RIGHT)
        # ----------------------------------------------------------------------
        splitter = QSplitter(Qt.Vertical)

        # Top Splitter: Embedded Matplotlib Real-Time Canvas
        self.canvas = MatplotlibCanvas(self)
        splitter.addWidget(self.canvas)

        # Bottom Splitter: Table and Champion Tabs
        bottom_frame = QWidget()
        bottom_layout = QHBoxLayout(bottom_frame)
        bottom_layout.setContentsMargins(0, 0, 0, 0)
        bottom_layout.setSpacing(10)

        # Bottom Left: Generational History Table
        table_group = QGroupBox("Generational Performance Log (Updates Once Per Gen)")
        table_layout = QVBoxLayout(table_group)
        self.table = QTableWidget(0, 9)
        self.table.setHorizontalHeaderLabels([
            "Gen", "Planner", "Best Fit", "Avg Fit", "Dist (m)", "Speed (m/s)", "Crashes", "Time (s)", "Window"
        ])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        table_layout.addWidget(self.table)
        bottom_layout.addWidget(table_group, stretch=3)

        # Bottom Right: Search Window per Gene and Champion Genome Parameter Cards
        right_tabs = QTabWidget()
        self.window_table = QTableWidget(0, 5)
        self.window_table.setHorizontalHeaderLabels(["Parameter", "Centre", "Window", "In Allowed Range", "At Limit"])
        self.window_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self.window_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.Stretch)
        self.window_table.verticalHeader().setVisible(False)
        self.window_table.verticalHeader().setDefaultSectionSize(26)
        self.window_table.setItemDelegateForColumn(3, WindowBarDelegate(self.window_table))
        self.window_table.setToolTip("Where the search looks now: about two thirds of the candidates lie in the window. "
                                     "CMA-ES only. A centre at a limit suggests that the allowed range is too narrow.")
        right_tabs.addTab(self.window_table, "Search Window")
        params_group = QGroupBox("Live Leaderboard & Champion Parameters (Option 2: SL-MPC)")
        params_layout = QVBoxLayout(params_group)

        self.txt_champion = QTextEdit()
        self.txt_champion.setReadOnly(True)
        params_layout.addWidget(self.txt_champion)
        right_tabs.addTab(params_group, "Champion")
        bottom_layout.addWidget(right_tabs, stretch=3)

        splitter.addWidget(bottom_frame)
        splitter.setSizes([450, 300])

        root_layout.addWidget(splitter)

    # --------------------------------------------------------------------------
    # CONTROLLER SLOTS
    # --------------------------------------------------------------------------
    def start_ga(self):
        p_name = "OPTION_2_SL_MPC"
        cores = self.cores_spin.value()
        pop_size = self.pop_spin.value()
        generations = self.gen_spin.value()
        resume = self.chk_resume.isChecked()
        preview = self.chk_preview.isChecked()
        seed_best = self.chk_seed_best.isChecked()
        use_track2 = self.chk_track2.isChecked()
        algo_choice = str(self.algo_combo.currentData())

        self.data_by_planner.clear()
        self.table.setRowCount(0)
        self.start_time = time.time()

        self.btn_start.setEnabled(False)
        self.btn_pause.setEnabled(True)
        self.btn_resume.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.btn_abort.setEnabled(True)
        self.planner_combo.setEnabled(False)
        self.algo_combo.setEnabled(False)
        self.cores_spin.setEnabled(False)
        self.pop_spin.setEnabled(False)
        self.gen_spin.setEnabled(False)
        self.chk_resume.setEnabled(False)
        self.chk_seed_best.setEnabled(False)
        self.chk_preview.setEnabled(False)
        self.chk_track2.setEnabled(False)

        self.worker = GAWorkerThread(
            planner_name=p_name,
            cores=cores,
            pop_size=pop_size,
            generations=generations,
            duration=EVALUATION_DURATION_S,
            resume=resume,
            preview=preview,
            algorithm=algo_choice,
            use_best_genome=seed_best,
            use_track2=use_track2,
        )
        self.worker.gen_completed.connect(self.on_generation_update)
        self.worker.status_changed.connect(self.on_status_change)
        self.worker.finished_all.connect(self.on_ga_finished)
        self.worker.start()

    def pause_ga(self):
        if self.worker:
            self.worker.pause()
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(True)

    def resume_ga(self):
        if self.worker:
            self.worker.resume_opt()
            self.btn_pause.setEnabled(True)
            self.btn_resume.setEnabled(False)

    def stop_ga(self):
        """Smoothly completes current generation, saves checkpoint & champions, and stops."""
        if self.worker:
            self.worker.stop_and_save()
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(False)
            self.btn_stop.setEnabled(False)

    def abort_ga(self):
        """Immediately force-kills all Webots processes, discards unsaved data, and terminates."""
        if self.worker:
            self.worker.abort()
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(False)
            self.btn_stop.setEnabled(False)
            self.btn_abort.setEnabled(False)


    def on_status_change(self, status: str):
        self.status_pill.setText(f" {status} ")
        if status == "RUNNING":
            self.status_pill.setStyleSheet("background-color: #065F46; color: #34D399; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        elif status == "PAUSED":
            self.status_pill.setStyleSheet("background-color: #78350F; color: #FBBF24; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        elif status == "COMPLETED":
            self.status_pill.setStyleSheet("background-color: #1E3A8A; color: #60A5FA; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        elif "PREVIEW" in status:
            self.status_pill.setStyleSheet("background-color: #3730A3; color: #A5B4FC; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        elif "STOPPING" in status:
            self.status_pill.setStyleSheet("background-color: #78350F; color: #FDBA74; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        elif "ABORT" in status:
            self.status_pill.setStyleSheet("background-color: #7F1D1D; color: #FCA5A5; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")
        elif "STOPPED" in status:
            self.status_pill.setStyleSheet("background-color: #78350F; color: #FDBA74; font-weight: bold; font-size: 12px; border-radius: 12px; padding: 4px 12px;")

    def on_ga_finished(self):
        self.btn_start.setEnabled(True)
        self.btn_pause.setEnabled(False)
        self.btn_resume.setEnabled(False)
        self.btn_stop.setEnabled(False)
        self.btn_abort.setEnabled(False)
        self.planner_combo.setEnabled(True)
        self.cores_spin.setEnabled(True)
        self.pop_spin.setEnabled(True)
        self.gen_spin.setEnabled(True)
        self.chk_resume.setEnabled(True)
        self.chk_seed_best.setEnabled(True)
        self.chk_preview.setEnabled(True)
        self.chk_track2.setEnabled(True)
        self.algo_combo.setEnabled(True)

    def _add_generation(self, gen: int, planner: str, crashes: int, time_s: float, **values: float):
        """One generation into the chart data and the table."""
        data = self.data_by_planner.setdefault(
            planner, {k: [] for k in ("gen", "best_fit", "mean_fit", "dist", "speed", "crashes", "width")})
        for key, value in dict(values, gen=gen, crashes=crashes).items():
            data[key].append(value)

        row_idx = self.table.rowCount()
        self.table.insertRow(row_idx)
        cells = [
            str(gen), planner.replace("OPTION_", "Opt").replace("_SL_MPC", "-MPC"), f"{values['best_fit']:.1f}",
            f"{values['mean_fit']:.1f}", f"{values['dist']:.2f}", f"{values['speed']:.2f}", str(crashes), f"{time_s:.1f}",
            f"{100.0 * values['width']:.1f} %" if np.isfinite(values["width"]) else "-",
        ]
        for col, text in enumerate(cells):
            self.table.setItem(row_idx, col, QTableWidgetItem(text))

    def _show_search_window(self, genes: Dict[str, List[float]]):
        self.window_table.setRowCount(len(genes))
        for row, (name, (centre, low, high, lo, hi)) in enumerate(genes.items()):
            shares = [(v - lo) / (hi - lo) for v in (low, centre, high)]
            limit = "minimum" if shares[1] < AT_LIMIT_SHARE else "maximum" if shares[1] > 1.0 - AT_LIMIT_SHARE else ""
            for col, text in ((0, name), (1, f"{centre:.3f}"), (2, f"{low:.3f} - {high:.3f}"), (4, limit)):
                item = QTableWidgetItem(text)
                if limit:
                    item.setForeground(QColor("#FBBF24"))
                self.window_table.setItem(row, col, item)
            bar = QTableWidgetItem()
            bar.setData(Qt.UserRole, shares)
            bar.setToolTip(f"Allowed: {lo:g} to {hi:g}")
            self.window_table.setItem(row, 3, bar)

    def on_generation_update(self, gen: int, planner: str, metrics: dict, genome: dict, fits: list, elapsed: float,
                             crashes: int = 0, search_window: Optional[dict] = None):
        search_window = search_window or {}
        best_fit = float(max(fits)) if fits else 0.0
        mean_fit = float(np.mean(fits)) if fits else 0.0
        dist_m = float(metrics.get("distance_m", 0.0))
        speed_mps = float(metrics.get("mean_speed_mps", 0.0))
        crashes_count = int(crashes) if crashes > 0 else sum(1 for f in fits if f < -2000.0)
        width = float(search_window.get("width", np.nan))

        # 1. Update Data Structure, Table and Search Window
        self._add_generation(gen, planner, crashes_count, elapsed, best_fit=best_fit, mean_fit=mean_fit,
                             dist=dist_m, speed=speed_mps, width=width)
        self.table.scrollToBottom()
        self._show_search_window(search_window.get("genes", {}))

        # 2. Update Plots
        self.canvas.update_plots(self.data_by_planner)

        # 3. Update Champion JSON Card
        self.champions[planner] = {
            "gen": gen,
            "best_fit": best_fit,
            "dist_m": dist_m,
            "speed_mps": speed_mps,
            "genes": genome,
        }

        json_obj = {
            "generation": gen,
            "planner": planner,
            "fitness": round(best_fit, 1),
            "distance_m": round(dist_m, 2),
            "mean_speed_mps": round(speed_mps, 2),
            "engine": "Curvilinear Slack-Constrained SL-MPC (C++ OSQP)",
            "genes_count": len(genome),
            "genes": genome,
        }
        json_str = json.dumps(json_obj, indent=2)
        self.txt_champion.setPlainText(json_str)

        # 4. Update Progress Bar & Overall Stats
        total_gens = self.gen_spin.value()
        pct = min(100, int((gen / max(1, total_gens)) * 100))
        self.progress_bar.setValue(pct)

        tot_elapsed = time.time() - self.start_time
        max_dist_overall = max([max(p["dist"]) for p in self.data_by_planner.values()] or [0.0])
        max_speed_overall = max([max(p["speed"]) for p in self.data_by_planner.values()] or [0.0])

        width_text = f" | Search Width: {100.0 * width:.1f} %" if np.isfinite(width) else ""
        self.lbl_stats.setText(
            f"Gen: {gen} / {total_gens} | Average Fit: {mean_fit:.0f}{width_text} | Max Dist: {max_dist_overall:.2f} m | Max Speed: {max_speed_overall:.2f} m/s | Elapsed: {tot_elapsed:.1f}s"
        )

    def _load_initial_champion_previews(self):
        """Pre-populates the parameter card with Option 2 SL-MPC champion genome or defaults."""
        p_name = "OPTION_2_SL_MPC"
        try:
            ckpt_path = os.path.join(CURR_DIR, f"best_genome_{p_name.lower()}.json")
            if not os.path.exists(ckpt_path):
                ckpt_path = os.path.join(OPTIMIZER_PROJECT_DIR, f"best_genome_{p_name.lower()}.json")
            if not os.path.exists(ckpt_path):
                ckpt_path = os.path.join(CURR_DIR, "ga_checkpoint.json")
            if not os.path.exists(ckpt_path):
                ckpt_path = os.path.join(OPTIMIZER_PROJECT_DIR, "ga_checkpoint.json")
            genome_cls = get_genome_class(p_name)
            if os.path.exists(ckpt_path):
                with open(ckpt_path, "r", encoding="utf-8") as f:
                    data = json.load(f)
                raw_genes = data.get("genes", data.get("best_genome", {}))
                full_genes = genome_cls(raw_genes).to_dict()
                data["genes"] = full_genes
                data["total_genes"] = len(full_genes)
                data["engine"] = "Curvilinear Slack-Constrained SL-MPC (OSQP)"
                self.txt_champion.setPlainText(json.dumps(data, indent=2))
            else:
                default_genes = genome_cls().to_dict()
                preview = {
                    "planner": p_name,
                    "status": "Ready for initial evaluation",
                    "engine": "Curvilinear Slack-Constrained SL-MPC (OSQP)",
                    "total_genes": len(default_genes),
                    "genes": default_genes,
                }
                self.txt_champion.setPlainText(json.dumps(preview, indent=2))
        except Exception as e:
            self.txt_champion.setPlainText(f"Error loading {p_name} preview: {e}")

    def _load_history_on_startup(self):
        """Loads historical generation records from ga_history.csv if available."""
        if not os.path.exists(HISTORY_CSV_FILE):
            return
        try:
            with open(HISTORY_CSV_FILE, "r", encoding="utf-8") as f:
                reader = csv.DictReader(f)
                rows = list(reader)

            if not rows:
                return

            for row in rows:
                self._add_generation(
                    int(row.get("Generation", 0)),
                    row.get("Planner", "OPTION_2_SL_MPC"),
                    int(float(row.get("Crash_Count", 0))),
                    float(row.get("Gen_Time_s", 0.0)),
                    best_fit=float(row.get("Best_Fitness", 0.0)),
                    mean_fit=float(row.get("Mean_Fitness", 0.0)),
                    dist=float(row.get("Best_Distance_m", 0.0)),
                    speed=float(row.get("Best_Speed_mps", 0.0)),
                    width=float(row.get("Search_Width") or np.nan),  # older runs did not record it
                )

            self.table.scrollToBottom()
            self.canvas.update_plots(self.data_by_planner)
            if os.path.exists(CHECKPOINT_FILE):
                with open(CHECKPOINT_FILE, "r", encoding="utf-8") as f:
                    self._show_search_window((json.load(f).get("search_window") or {}).get("genes", {}))

            last_row = rows[-1]
            last_gen = int(last_row.get("Generation", len(rows)))
            max_dist_overall = max([max(p["dist"]) for p in self.data_by_planner.values()] or [0.0])
            max_speed_overall = max([max(p["speed"]) for p in self.data_by_planner.values()] or [0.0])
            best_fit_overall = max([max(p["best_fit"]) for p in self.data_by_planner.values()] or [0.0])
            self.lbl_stats.setText(
                f"History Loaded: Gen {last_gen} | Best Fit: {best_fit_overall:.1f} | Max Dist: {max_dist_overall:.2f} m | Max Speed: {max_speed_overall:.2f} m/s"
            )
            pct = min(100, int((last_gen / max(1, self.gen_spin.value())) * 100))
            self.progress_bar.setValue(pct)
            self.on_status_change(f"READY (Gen {last_gen} Loaded)")
        except Exception as e:
            print(f"[GA Dashboard] Note: Could not load history from {HISTORY_CSV_FILE}: {e}", flush=True)

    def closeEvent(self, event):
        """Cleanly abort and kill all Webots processes if window is closed."""
        if self.worker:
            self.worker.abort()
        event.accept()


def main():
    app = QApplication(sys.argv)
    window = GADashboardGUI()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
