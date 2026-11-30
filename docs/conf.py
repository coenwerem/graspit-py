"""Sphinx configuration for the graspit-py manual."""

from markupsafe import Markup

project = "graspit-py"
extensions = ["myst_parser"]
exclude_patterns = ["_build", ".DS_Store"]
myst_enable_extensions = ["dollarmath"]
myst_heading_anchors = 3
nitpicky = True

html_theme = "furo"
html_title = "graspit-py Documentation"
html_theme_options = {
    "light_css_variables": {
        "color-brand-primary": "#0d47a1",
        "color-brand-content": "#0d47a1",
    },
    "dark_css_variables": {
        "color-brand-primary": "#82b1ff",
        "color-brand-content": "#82b1ff",
    },
}
pygments_style = "friendly"
pygments_dark_style = "monokai"
html_show_sourcelink = False
html_static_path = ["_static"]
html_favicon = "_static/graspit-docs.svg"
html_css_files = ["hand-gallery.css"]

html_context = {
    "copyright": Markup('2026, <a href="https://clintonenwerem.com/">Clinton Enwerem</a>'),
}
