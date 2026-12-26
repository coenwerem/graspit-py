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
html_baseurl = "https://clintonenwerem.com/graspit-py/"
html_theme_options = {
    "light_css_variables": {
        "color-brand-primary": "#0d47a1",
        "color-brand-content": "#0d47a1",
    },
    "dark_css_variables": {
        "color-brand-primary": "#82b1ff",
        "color-brand-content": "#82b1ff",
    },
    "source_repository": "https://github.com/coenwerem/graspit-py/",
    "source_branch": "main",
    "source_directory": "docs/",
    "top_of_page_buttons": ["view"],
    "footer_icons": [
        {
            "name": "GitHub",
            "url": "https://github.com/coenwerem/graspit-py",
            "html": """
                <svg stroke="currentColor" fill="currentColor" stroke-width="0" viewBox="0 0 16 16">
                    <path fill-rule="evenodd" d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27.68 0 1.36.09 2 .27 1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0 0 16 8c0-4.42-3.58-8-8-8z"/>
                </svg>
            """,
            "class": "",
        },
        {
            "name": "Paper (arXiv:2611.29011)",
            "url": "https://arxiv.org/abs/2611.29011",
            "html": """
                <svg stroke="currentColor" fill="none" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" viewBox="0 0 24 24">
                    <path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8z"/>
                    <polyline points="14 2 14 8 20 8"/>
                    <line x1="8" y1="13" x2="16" y2="13"/>
                    <line x1="8" y1="17" x2="14" y2="17"/>
                </svg>
            """,
            "class": "",
        },
    ],
}
pygments_style = "friendly"
pygments_dark_style = "monokai"
html_show_sourcelink = False
html_static_path = ["_static"]
html_favicon = "_static/graspit-docs.svg"
html_css_files = ["hand-gallery.css"]
html_js_files = ["viewer-lightbox.js"]

html_context = {
    "copyright": Markup('2026, <a href="https://clintonenwerem.com/">Clinton Enwerem</a>'),
}


def _normalize_canonical_url(app, pagename, templatename, context, doctree):
    pageurl = context.get("pageurl")
    if pageurl and pageurl.endswith("/index.html"):
        context["pageurl"] = pageurl[: -len("index.html")]


def setup(app):
    app.connect("html-page-context", _normalize_canonical_url)
