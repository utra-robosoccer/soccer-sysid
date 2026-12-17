"""Interactive browser for data/raw recordings.

Run:  .venv/bin/python experiments/viewer.py   then open http://localhost:8050

Pick a folder, tick CSVs (selections persist while you browse other folders,
so runs from different folders can be compared), tick the columns to plot.
Each column gets its own stacked subplot; all subplots share the time axis.
"""
import os
from pathlib import Path

import pandas as pd
import plotly.graph_objects as go
from dash import Dash, Input, Output, State, dcc, html
from plotly.subplots import make_subplots

DATA_ROOT = Path(__file__).resolve().parents[1] / "data" / "raw"
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd",
          "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22", "#17becf"]


def list_folders():
    """Folders under data/raw that directly contain CSVs, as relative paths."""
    folders = sorted({p.parent.relative_to(DATA_ROOT).as_posix()
                      for p in DATA_ROOT.rglob("*.csv")})
    return folders


def list_csvs(folder):
    return sorted(p.name for p in (DATA_ROOT / folder).glob("*.csv"))


app = Dash(__name__, title="soccer-sysid data viewer")

app.layout = html.Div(
    style={"display": "flex", "fontFamily": "sans-serif", "height": "100vh"},
    children=[
        html.Div(
            style={"width": "26rem", "padding": "1rem", "overflowY": "auto",
                   "borderRight": "1px solid #ccc", "flexShrink": 0},
            children=[
                html.H3("data/raw"),
                html.Label("Folder"),
                dcc.Dropdown(id="folder", options=list_folders(),
                             value=(list_folders() or [None])[0],
                             clearable=False),
                html.Div(style={"height": "0.5rem"}),
                dcc.Checklist(id="files", options=[], value=[],
                              style={"fontSize": "0.8rem"},
                              labelStyle={"display": "block"}),
                html.Div(style={"height": "0.5rem"}),
                html.Div(id="selected-label", style={"fontWeight": "bold"}),
                html.Button("Clear selection", id="clear", n_clicks=0),
                html.Hr(),
                html.Label("Columns"),
                dcc.Checklist(id="columns", options=[], value=["act_rad"],
                              labelStyle={"display": "block"}),
                dcc.Store(id="selected", data=[]),
            ],
        ),
        html.Div(dcc.Graph(id="graph", style={"height": "100%"}),
                 style={"flexGrow": 1, "padding": "0.5rem"}),
    ],
)


@app.callback(
    Output("files", "options"), Output("files", "value"),
    Input("folder", "value"), Input("selected", "data"))
def show_folder(folder, selected):
    if not folder:
        return [], []
    names = list_csvs(folder)
    checked = [n for n in names if f"{folder}/{n}" in selected]
    return names, checked


@app.callback(
    Output("selected", "data"), Output("selected-label", "children"),
    Input("files", "value"), Input("clear", "n_clicks"),
    State("folder", "value"), State("selected", "data"),
    prevent_initial_call=True)
def update_selection(checked, n_clicks, folder, selected):
    from dash import ctx
    if ctx.triggered_id == "clear":
        new = []
    else:
        # Replace this folder's entries with what is currently checked;
        # entries from other folders stay selected.
        keep = [s for s in selected if os.path.dirname(s) != folder]
        new = keep + [f"{folder}/{n}" for n in checked]
    return new, f"{len(new)} file(s) selected"


@app.callback(
    Output("columns", "options"), Output("columns", "value"),
    Input("selected", "data"), State("columns", "value"))
def update_columns(selected, current):
    cols = []
    for rel in selected:
        for c in pd.read_csv(DATA_ROOT / rel, nrows=0).columns:
            if c != "t_s" and c not in cols:
                cols.append(c)
    value = [c for c in (current or []) if c in cols]
    if not value and "act_rad" in cols:
        value = ["act_rad"]
    return cols, value


@app.callback(
    Output("graph", "figure"),
    Input("selected", "data"), Input("columns", "value"))
def update_graph(selected, columns):
    if not selected or not columns:
        fig = go.Figure()
        fig.add_annotation(text="select files and columns",
                           showarrow=False, font=dict(size=16))
        return fig

    fig = make_subplots(rows=len(columns), cols=1, shared_xaxes=True,
                        subplot_titles=columns, vertical_spacing=0.04)
    for i, rel in enumerate(selected):
        df = pd.read_csv(DATA_ROOT / rel)
        color = COLORS[i % len(COLORS)]
        for row, col in enumerate(columns, start=1):
            if col not in df:
                continue
            fig.add_trace(
                go.Scattergl(x=df["t_s"], y=df[col], name=rel,
                             legendgroup=rel, showlegend=(row == 1),
                             line=dict(color=color, width=1)),
                row=row, col=1)
    fig.update_xaxes(title_text="t (s)", row=len(columns), col=1)
    fig.update_layout(margin=dict(l=50, r=20, t=30, b=40),
                      legend=dict(orientation="h", y=-0.08),
                      uirevision="keep")  # keep zoom when toggling traces
    return fig


if __name__ == "__main__":
    app.run(debug=False, port=8050)
