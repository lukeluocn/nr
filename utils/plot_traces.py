#! /usr/bin/env python3

# Copyright (c) 2024 Centre Tecnologic de Telecomunicacions de Catalunya (CTTC)
#
# SPDX-License-Identifier: GPL-2.0-only

import argparse

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.animation import FuncAnimation


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("-i")
    parser.add_argument("-o")

    args = parser.parse_args()

    df = pd.read_csv(args.i, sep=":")
    # Convert from ns to s
    df["Time"] = df["Time"].str.replace("ns", "").astype(float) * 1e-9

    # Get unique timestamps
    times = np.sort(df["Time"].unique())

    # Set up the 3D figure
    fig = plt.figure()
    ax = fig.add_subplot(111, projection="3d")

    # Plot Earth as a sphere
    radius = 6371e3
    u, v = np.mgrid[0 : 2 * np.pi : 50j, 0 : np.pi : 25j]
    # Formula for Sphere Parametrization
    xs = radius * np.cos(u) * np.sin(v)
    ys = radius * np.sin(u) * np.sin(v)
    zs = radius * np.cos(v)
    ax.plot_wireframe(xs, ys, zs, color="lightblue", linewidth=0.6, alpha=1)

    # Initialize scatter
    scatter = ax.scatter([], [], [], color="red", s=5)

    # Updates data for each frame
    def update(frame):
        current_time = times[frame]
        data = df[df["Time"] == current_time]
        # generate points from 'data'
        scatter._offsets3d = (data["x"], data["y"], data["z"])
        ax.set_title(f"Time = {current_time:.2f} s")
        return (scatter,)

    # interval : Delay between frames in milliseconds
    # blit : Whether blitting is used to optimize drawing
    ani = FuncAnimation(fig, update, frames=len(times), interval=100, blit=True)
    ani.save(args.o, writer="ffmpeg", fps=30)


if __name__ == "__main__":
    main()
