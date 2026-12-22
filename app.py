"""Streamlit entry point for the robotic cooling cell."""
import streamlit as st

from ui import demo, overview, theory

TITLE = "Robotic PVC Cooling with Model Predictive Control"
st.set_page_config(page_title=TITLE, layout="wide")
st.title(TITLE, anchor=False)

cell_tab, run_tab, models_tab = st.tabs(
    ["Cell Overview", "Run the Demo", "Models & Control"]
)
with cell_tab:
    overview.render()
with run_tab:
    demo.render()
with models_tab:
    theory.render()
