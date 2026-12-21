"""Compose the predeclared stopping criterion from preserved raw audit fields."""
def outcome_flags(legacy_arrival,strict_stopping_pass,final_distance):
    operational=bool(legacy_arrival) and strict_stopping_pass is True
    return dict(legacy_arrival=bool(legacy_arrival),operational_success=operational,strict25=operational and final_distance<=.25)
