"""Chart exclusions shared by production catalogs and preview preparation."""

EXCLUDED_CHART_IDS = frozenset(('designant:past', 'designant:present'))


def included(chart_id):
    return chart_id not in EXCLUDED_CHART_IDS
