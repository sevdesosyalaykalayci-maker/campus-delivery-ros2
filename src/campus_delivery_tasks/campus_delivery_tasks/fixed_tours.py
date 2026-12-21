"""
Fixed tours: the "3 tours" presentation scenario (KAMPUS_PLANI.md §6.8).

Every tour the depot robot (heavy) loads at the station, delivers its own heavy parcel at
its stop and waits there; the carrier (agile) meets it at that stop, takes the light parcels
and delivers them in the given order.  The depot leaves the stop only after the carrier has
loaded, then drives back to the station for the next tour.  Tour order and stop order are
taken from the mission file as they are: nothing is planned or re-ordered.

Mission YAML (``fixed_tours`` section, see config/mobile_depot_3tur.yaml)::

    fixed_tours:
      station: station            # where the depot loads (campus_layout.yaml location)
      station_load_time_s: 10     # depot loading at the station
      depot_return: true          # depot drives back to the station after the last tour
      carrier_return: true        # carrier too
      tours:
        - depot: {id: H1, location: dining_hall, kg: 25}
          carrier:
            - {id: L1a, location: square, kg: 5}
            - {id: L1b, location: square_north, kg: 5}

``depot`` may also give ``depot_pose`` / ``loading_pose`` like a ``depot_schedule`` stop.
This module is ROS-free (parsing, checks, the summary table); the mobile_depot_manager node
runs it.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .mobile_depot import _pose, Delivery


@dataclass
class FixedTour:
    """One tour: the depot's own delivery (its parking stop) and the carrier's drop-offs."""

    location: str                       # depot stop = the depot's own delivery
    depot_parcel: Delivery
    carrier: List[Delivery]             # in delivery order
    depot_kg: float = 0.0
    carrier_kg: List[float] = field(default_factory=list)
    depot_pose: Optional[Tuple[float, float, float]] = None     # where the depot parks
    loading_pose: Optional[Tuple[float, float, float]] = None   # where the carrier loads


@dataclass
class FixedMission:
    """The ``fixed_tours`` section: station, tours in order, depot/carrier options."""

    station: str
    tours: List[FixedTour]
    station_load_time_s: float = 10.0
    depot_return: bool = True
    carrier_return: bool = True


def _delivery(e, default_id: str) -> Tuple[Delivery, float]:
    if isinstance(e, str):
        return Delivery(default_id, e), 0.0
    return (Delivery(str(e.get('id', default_id)), str(e['location']), int(e.get('parcels', 1))),
            float(e.get('kg', 0.0)))


def load_fixed_tours(cfg: dict, layout: Optional[dict] = None) -> Optional[FixedMission]:
    """
    Read the ``fixed_tours`` section of a mission YAML; None when there is none.

    With ``layout`` (campus_layout.yaml) the names are checked: every place must exist, the
    depot's stops and the station must not be ``narrow_only`` (heavy does not fit through
    the gates), and delivery ids must be unique.  Raises ValueError otherwise.
    """
    sec = cfg.get('fixed_tours')
    if not sec:
        return None
    tours = []
    for i, e in enumerate(sec.get('tours') or []):
        dep, dep_kg = _delivery(e['depot'], f'H{i + 1}')
        dep_e = e['depot'] if isinstance(e['depot'], dict) else {}
        carrier, kgs = [], []
        for k, c in enumerate(e.get('carrier') or []):
            d, kg = _delivery(c, f'L{i + 1}{chr(ord("a") + k)}')
            carrier.append(d)
            kgs.append(kg)
        tours.append(FixedTour(dep.location, dep, carrier, dep_kg, kgs,
                               _pose(dep_e.get('depot_pose')), _pose(dep_e.get('loading_pose'))))
    mission = FixedMission(str(sec.get('station', 'station')), tours,
                           float(sec.get('station_load_time_s', 10.0)),
                           bool(sec.get('depot_return', True)),
                           bool(sec.get('carrier_return', True)))
    if not tours:
        raise ValueError('fixed_tours: no tours')
    if layout is not None:
        check_fixed_tours(mission, layout)
    return mission


def check_fixed_tours(mission: FixedMission, layout: dict) -> None:
    """Raise ValueError if a place is unknown, a depot place is narrow_only or an id repeats."""
    locs: Dict[str, dict] = layout['locations']
    errors = []
    depot_places = [mission.station] + [t.location for t in mission.tours]
    for name in depot_places:
        if name not in locs:
            errors.append(f'unknown place {name!r}')
        elif locs[name].get('narrow_only'):
            errors.append(f'{name!r} is narrow_only: the depot robot does not fit there')
    ids = []
    for t in mission.tours:
        ids.append(t.depot_parcel.delivery_id)
        for d in t.carrier:
            ids.append(d.delivery_id)
            if d.location not in locs:
                errors.append(f'unknown place {d.location!r}')
    dup = sorted({i for i in ids if ids.count(i) > 1})
    if dup:
        errors.append(f'delivery ids used twice: {dup}')
    if errors:
        raise ValueError('fixed_tours: ' + '; '.join(errors))


def describe_fixed(mission: FixedMission) -> str:
    """Multi-line summary of the fixed tours."""
    lines = [f'station {mission.station}, {len(mission.tours)} tours (fixed order)']
    for i, t in enumerate(mission.tours):
        kg = f' {t.depot_kg:g} kg' if t.depot_kg else ''
        car = ' -> '.join(f'{d.delivery_id}@{d.location}' for d in t.carrier) or '-'
        lines.append(f'  tour {i + 1}: depot {t.depot_parcel.delivery_id}@{t.location}{kg}'
                     f' | carrier loads at {t.location}: {car}')
    return '\n'.join(lines)


def _mmss(t: Optional[float]) -> str:
    if t is None:
        return '-'
    t = max(0.0, t)
    return f'{int(t // 60)}:{int(t % 60):02d}'


def timeline_table(events: List[Dict[str, Optional[float]]]) -> str:
    """
    Markdown table like KAMPUS_PLANI §6.8 from per-tour event times (mission seconds).

    Keys per tour: ``depot_parked`` (depot at its stop), ``carrier_arrived`` (carrier at
    the loading pose), ``loaded`` (carrier finished loading = the depot may leave),
    ``carrier_done`` (last drop-off of the tour).  The rendezvous is when both are there;
    the depot's wait runs from its parking until the carrier has loaded (its own
    unloading included), the carrier's wait from its arrival until the depot is parked.
    """
    rows = ['| Tur | Buluşma | heavy bekleme | agile bekleme | Tur sonu |',
            '|---|---|---|---|---|']
    for i, e in enumerate(events):
        parked, arrived = e.get('depot_parked'), e.get('carrier_arrived')
        loaded, done = e.get('loaded'), e.get('carrier_done')
        meet = max(parked, arrived) if parked is not None and arrived is not None else None
        h_wait = (loaded - parked) if loaded is not None and parked is not None else None
        a_wait = (max(0.0, parked - arrived)
                  if parked is not None and arrived is not None else None)
        rows.append(f'| {i + 1} | {_mmss(meet)} | '
                    f'{"-" if h_wait is None else f"{h_wait:.0f} s"} | '
                    f'{"-" if a_wait is None else f"{a_wait:.0f} s"} | {_mmss(done)} |')
    return '\n'.join(rows)
