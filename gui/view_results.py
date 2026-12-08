"""Inspect calibration and evaluation JSON files in a Tk window."""

import json
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, ttk

ROOT = Path(__file__).resolve().parents[1]


def main():
    window = tk.Tk()
    window.title("SO-101 Eye-to-Hand Calibration")
    window.geometry("720x500")
    toolbar = ttk.Frame(window, padding=8)
    toolbar.pack(fill="x")
    content = tk.Text(window, wrap="word", padx=12, pady=12, state="disabled")
    content.pack(fill="both", expand=True)

    def display(paths):
        sections = []
        for path in paths:
            try:
                data = json.loads(path.read_text())
                sections.append(f"{path.name}\n{json.dumps(data, indent=2)}")
            except (OSError, ValueError) as error:
                sections.append(f"{path.name}\n{error}")
        content.configure(state="normal")
        content.delete("1.0", "end")
        content.insert("1.0", "\n\n".join(sections))
        content.configure(state="disabled")

    def defaults():
        display([ROOT / "results/calibration.json", ROOT / "results/evaluation.json"])

    def browse():
        path = filedialog.askopenfilename(initialdir=ROOT / "results", filetypes=[("JSON", "*.json")])
        if path:
            display([Path(path)])

    ttk.Button(toolbar, text="Reload project results", command=defaults).pack(side="left", padx=4)
    ttk.Button(toolbar, text="Open JSON…", command=browse).pack(side="left", padx=4)
    defaults()
    window.mainloop()


if __name__ == "__main__":
    main()
