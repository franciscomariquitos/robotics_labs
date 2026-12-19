"""Resposta digital de Butterworth e figuras de diagnóstico dos sensores."""

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import sosfreqz

from src.attitude import filter_signal, lowpass_sos
from src.imu import G
from validation.common import save_figure


ORDERS = (1, 2, 4, 6)
CUTOFFS = (2, 4, 6, 8, 10, 15, 20, 30)
MODES = ("causal", "offline")
COLORS = {"raw": "#535d69", "causal": "#006d8f", "offline": "#975000",
          "ci": "#763e95", "eskf6_rest": "#107848",
          "truth": "#20242b"}


def config_label(config):
    """Descrição breve do candidato para os resultados e legendas."""
    return f"N={config['order']}, {config['cutoff_hz']:g} Hz, {config['mode']}"


def filtered(record, channel, config, **options):
    """Aplica um perfil ao canal pedido, preservando a máscara de validade."""
    samples = record[channel]
    valid = np.isfinite(samples).all(axis=1) & record.get("valid", True)
    values, edges = filter_signal(record["t"], samples, valid, **config, **options)
    return values, edges


def response(fs, config):
    """Calcula ganho, fase desenrolada e atraso de grupo da resposta digital."""
    f = np.linspace(0, fs / 2, 4096, endpoint=False)
    sos = lowpass_sos(fs, config["cutoff_hz"], order=config["order"])
    _, h = sosfreqz(sos, worN=f, fs=fs)
    phase = np.unwrap(np.angle(h))
    # O atraso de grupo é -dφ/dω. Multiplicamos por 1000 para obter ms.
    delay = -np.gradient(phase, 2 * np.pi * f) * 1000
    magnitude = abs(h)
    # As passagens em sentidos opostos cancelam a fase no interior e
    # multiplicam as magnitudes. As extremidades continuam sujeitas ao padding.
    if config["mode"] == "offline":
        magnitude = magnitude**2
        phase = np.zeros_like(phase)
        delay = np.zeros_like(delay)
    return f, magnitude, phase, delay


def marks(ax, record, rest=None, *, sensors=("sat_acc", "sat_gyro")):
    """Assinala alertas com marcas no rodapé e intervalos com sombreamento."""
    t = record["t"]
    for sensor, (marker, y, label) in zip(("sat_acc", "sat_gyro"),
                                         (("|", .035, "Accel near limit"), ("x", .08, "Gyro near limit"))):
        flagged = record.get(sensor)
        if sensor in sensors and flagged is not None and flagged.any():
            ax.plot(t[flagged], np.full(flagged.sum(), y), marker, color="#9b414c",
                    ms=3, alpha=.8, ls="none", transform=ax.get_xaxis_transform(), label=label)
    dt = np.diff(t)
    # As lacunas são desenhadas no intervalo entre duas amostras e as
    # marcas de gama permanecem no rodapé, qualquer que seja a escala Y.
    invalid = (dt <= 0) | (dt > 1.5*np.median(dt))
    if "valid" in record:
        invalid |= ~record["valid"][:-1] | ~record["valid"][1:]
    if invalid.any():
        ax.fill_between(t, 0, 1, where=np.r_[invalid, False] | np.r_[False, invalid],
                        color="#9b414c", alpha=.14, transform=ax.get_xaxis_transform(),
                        label="Invalid interval")
    if rest is not None and rest.any():
        ax.fill_between(t, 0, 1, where=rest, color=COLORS["eskf6_rest"], alpha=.1,
                        transform=ax.get_xaxis_transform(), label="Detected rest")


def plot_signals(record, path, *, calibrated=True, rest=None):
    """Mostra cada eixo e as duas normas, com os alertas da aquisição."""
    columns = (record["acc"], np.rad2deg(record["gyro"]))
    acc_unit = "m/s²" if calibrated else "mg"
    fig, axs = plt.subplots(4, 2, figsize=(8.2, 7.2), sharex=True, layout="constrained")
    for col, (name, values, unit) in enumerate(zip(("Specific force", "Angular velocity"), columns, (acc_unit, "deg/s"))):
        axs[0, col].set_title(name)
        for row, axis in enumerate("XYZ"):
            axs[row, col].plot(record["t"], values[:, row], color=COLORS["raw"], lw=.8)
            axs[row, col].set_ylabel(f"{axis} [{unit}]")
            marks(axs[row, col], record, rest)
    axs[-1, 0].plot(record["t"], np.linalg.norm(columns[0], axis=1)/(G if calibrated else 1000),
                    color=COLORS["raw"], lw=.8)
    axs[-1, 0].axhline(1, color="#858b92", ls="--", lw=.7)
    axs[-1, 0].set(ylabel="Force norm [g]", xlabel="Time [s]")
    axs[-1, 1].plot(record["t"], np.linalg.norm(columns[1], axis=1), color=COLORS["raw"], lw=.8)
    axs[-1, 1].set(ylabel="Rate norm [deg/s]", xlabel="Time [s]")
    for ax in axs[-1]:
        marks(ax, record, rest)
    for ax in axs.flat:
        ax.grid(alpha=.2)
    handles, labels = axs[0, 0].get_legend_handles_labels()
    if labels:
        fig.legend(handles, labels, ncol=min(4, len(labels)), loc="outside upper center",
                   frameon=False, fontsize=8)
    save_figure(fig, path)


