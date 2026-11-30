"""
forest_density_core.py - puuston runkoluvun ja pohjapinta-alan arviointi LiDAR-datasta.

Ei ROS- eikä CARLA-riippuvuuksia: syötteenä anturin koordinaatiston pisteet (N x 3) ja
anturin asento kiinteässä koordinaatistossa (4 x 4 -matriisi). ROS 2 -solmu
(tree_counter_node.py) hoitaa viestit, TF:n ja RViz2-markkerit.

Menetelmä:
  1) paikallinen kertymäkartta (viimeiset ACCUM_WINDOW_S sekuntia, 3 cm voxelit),
  2) maanpintamalli ruudukkona -> korkeus maanpinnasta,
  3) rungot: DBSCAN-siemenet 1.0-1.6 m + RANSAC-ympyrät 8 leikkeeseen 0.5-2.5 m,
     rinnankorkeusläpimitta kapenemismallista,
  4) globaali puukartta (sijainti, DBH, havaintomäärä),
  5) kaadon tunnistus tuoreesta skannauksesta: näkyvyystarkistus + luotettavuusluku + kanto.
"""
import math
from collections import deque

import numpy as np
from scipy.spatial import cKDTree
from sklearn.cluster import DBSCAN

# --- 1. LIDAR JA KOEALA ---
SAMPLE_RADIUS = 11.0               # Virtuaalisen koealan säde (11 m -> 380.13 m²)
LIDAR_HEIGHT_M = 2.5               # Anturin korkeus maasta (käytetään vain, jos maanpintamallia ei vielä ole)
BEAM_DIVERGENCE_RAD = math.radians(0.18)
INITIAL_BEAM_DIAM = 0.0095
# Säteen leviämisen korjaus läpimittaan. CARLAn ray_cast-LiDARin säteet ovat ideaalisia viivoja,
# joten simulaatiossa korjaus vain pienentäisi läpimittaa väärin. Oikealla Ousterilla kytke päälle.
APPLY_BEAM_CORRECTION = False

# --- 2. RAPORTOINTI ---
METRIC_WINDOW_S = 3.0              # Liukuvan keskiarvon ikkuna (s, viestien aikaleimoista)
WARMUP_S = 3.0                     # Alkujakso, jota ei lasketa koko ajon keskiarvoon
CONFIRM_HITS = 5                   # Puu lasketaan mukaan, kun se on havaittu näin monella tunnistuskierroksella

# --- 2b. PAIKALLINEN KERTYMÄKARTTA ---
ROI_MIN_DIST, ROI_MAX_DIST = 1.8, 15.0   # Tunnistusalue anturista (m, vaakaetäisyys)
ROI_MAX_Z_LOCAL = 1.5              # Yli 1.5 m anturin yläpuolella olevat pisteet (latvukset) jätetään pois
ACCUM_WINDOW_S = 1.5               # Kertymäkartan pituus
ACCUM_VOXEL_M = 0.03               # Harvennus 3 cm kuutioihin
GROUND_GRID_M = 1.0                # Maanpintamallin ruutukoko
DETECT_PERIOD_S = 0.2              # Runkotunnistus 5 Hz; kaadon tarkistus jokaisesta viestistä

# --- 2c. MONILEIKESOVITUS ---
SEED_Z_MIN, SEED_Z_MAX = 1.0, 1.6  # Siemenleike, josta rungot etsitään DBSCANilla
SEED_EPS = 0.25
SEED_MIN_POINTS = 10
SEED_VOXEL_M = 0.04                # Siemenpisteiden 2D-harvennus ennen DBSCANia
STABLE_ESTIMATES = 15              # Puu on vakiintunut, kun sille on kertynyt näin monta läpimitta-arviota
REFIT_EVERY = 4                    # Vakiintunut puu sovitetaan uudelleen joka 4. tunnistuskierros
STEM_Z_MIN, STEM_Z_MAX = 0.5, 2.5  # Rungon korkeusalue, jolta leikkeet sovitetaan
SLICE_HEIGHT = 0.25                # -> 8 leikettä
SLICE_MIN_POINTS = 8
SLICE_MAX_RMSE = 0.03              # Leikkeen ympyräsovituksen suurin sallittu RMSE (m)
SLICE_MIN_ARC_DEG = 70.0           # Leikkeen pisteiden pitää kattaa vähintään tämä kaari
MIN_VALID_SLICES = 3               # Runko hyväksytään, kun näin monta leikettä on kelvollisia
STEM_MAX_AXIS_DEV_M = 0.06         # Leikkeen keskipisteen suurin poikkeama rungon akselista
R_MIN, R_MAX = 0.03, 0.45          # Sallittu rungon säde (m)
RANSAC_ITERS = 64
RANSAC_TOL = 0.015                 # Inlier-raja RANSACissa (m)
RANSAC_MAX_POINTS = 120            # Hypoteesien pisteytykseen käytettävä otos
BREAST_HEIGHT = 1.3
TAPER_MIN, TAPER_MAX = -0.15, 0.02 # Sallittu kapeneminen (m säteessä / m korkeudessa)
DBH_HISTORY = 60                   # Montako viimeisintä läpimitta-arviota puulle säilytetään

# --- 3. KAADON TUNNISTUS PELKÄLLÄ LIDARILLA ---
VIS_Z_MIN, VIS_Z_MAX = 0.8, 1.8    # Runkoleikkeen korkeus näkyvyystarkistuksessa
VIS_MIN_DIST = 3.5                 # Alle tämän rinnankorkeus jää LiDARin alemman FOV:n alle
VIS_MAX_DIST = 14.0
VIS_ANG_MARGIN_M = 0.15
VIS_RANGE_TOL = 0.30
VIS_MIN_POINTS = 3
# Viesti voi sisältää vain osan kierroksesta (CARLA: fixed_delta < 1 / rotation_frequency).
# Puu tarkistetaan vain, jos sen suunta on mukana viestissä.
COVERAGE_BIN_DEG = 2.0
COVERAGE_MIN_POINTS = 5

LO_HIT = 0.5
LO_MISS = 0.5
LO_MAX = 3.0
LO_REMOVE_STUMP = -1.0             # Poistoraja kun kanto on havaittu
LO_REMOVE = -3.0                   # Poistoraja ilman kantoa

STUMP_Z_MIN, STUMP_Z_MAX = 0.10, 0.50
STUMP_MIN_DIST = 5.5
STUMP_RADIUS_MARGIN = 0.15
STUMP_MIN_POINTS = 5
STUMP_CONFIRM = 3

NOISE_PRUNE_FRAMES = 30            # Vahvistamaton havainto poistetaan kohinana, jos ei näy taas


class GlobalTreeMap:
    """
    Ylläpitää globaalia puukarttaa (SLAM-periaate): yhdistää peräkkäisiä LiDAR-havaintoja,
    tarkentaa sijainti- ja läpimitta-arviota ja tunnistaa kaadetut puut pelkän LiDARin avulla:
      1) näkyvyystarkistus (seen / occluded / missing) jokaiselle vahvistetulle puulle,
      2) log-odds-luotettavuusluku, johon kertyy näyttö usealta skannaukselta,
      3) kantotunnistus, joka vahvistaa kaadon ja nopeuttaa poistoa.
    """
    def __init__(self, match_radius=0.45):
        self.trees = {}
        self.next_id = 1
        self.match_radius = match_radius
        self.felled_events = []   # (tree_id, frame, x, y, peruste)

    @staticmethod
    def tree_radius(tree):
        return max(0.05, float(np.median(tree['dbh_list'])) / 2.0)

    def render_signature(self):
        """
        Tiivis kuvaus piirrettävistä puista. Jos se ei muutu, Open3D-meshiä ei tarvitse rakentaa uudelleen.
        Sijainti pyöristetään 5 cm:iin ja säde 1 cm:iin, jotta pienet keskiarvon heilahdukset eivät pakota piirtämään.
        """
        sig = []
        for tid, t in self.trees.items():
            if t['hits'] < CONFIRM_HITS:
                continue
            sig.append((tid, t['status'], t.get('vis_state', 'seen'),
                        round(t['x'] * 20), round(t['y'] * 20), round(self.tree_radius(t) * 100)))
        return tuple(sig)

    def update(self, detections, frame_idx):
        """
        Yhdistää kertymäkartasta tunnistetut rungot puukarttaan (sijainti, läpimitta, havaintomäärä).
        Luotettavuuslukua EI päivitetä tässä, koska kertymäkartassa näkyy vielä hetken
        jo kaadetunkin puun pisteitä; olemassaolon näyttö tulee vain tuoreesta skannauksesta
        (update_visibility).
        """
        felled_xy = [(t['x'], t['y']) for t in self.trees.values() if t['status'] == 'felled']
        for det in detections:
            if det.get('keepalive'):
                t = self.trees.get(det['tid'])
                if t is not None and t['status'] == 'standing':
                    t['hits'] += 1
                    t['last_seen'] = frame_idx
                continue
            # Kaadetun puun kohdalle ei synny uutta puuta (kertymäkartan vanhat pisteet)
            if any(math.hypot(det['x'] - fx, det['y'] - fy) < self.match_radius * 1.5 for fx, fy in felled_xy):
                continue

            best_id = None
            best_dist = self.match_radius
            for tid, tree in self.trees.items():
                if tree['status'] != 'standing':
                    continue
                d = math.hypot(det['x'] - tree['x'], det['y'] - tree['y'])
                if d < best_dist:
                    best_dist = d
                    best_id = tid

            if best_id is not None:
                t = self.trees[best_id]
                w = min(t['hits'], 10)
                t['x'] = (t['x'] * w + det['x']) / (w + 1)
                t['y'] = (t['y'] * w + det['y']) / (w + 1)
                t['dbh_list'].append(det['dbh_m'])
                if len(t['dbh_list']) > DBH_HISTORY:
                    del t['dbh_list'][0]
                t['hits'] += 1
                t['last_seen'] = frame_idx
                t['ground_z'] = 0.9 * t['ground_z'] + 0.1 * det['ground_z']
            else:
                self.trees[self.next_id] = {
                    'x': det['x'],
                    'y': det['y'],
                    'dbh_list': [det['dbh_m']],
                    'hits': 1,
                    'last_seen': frame_idx,
                    'logodds': LO_HIT,
                    'stump_hits': 0,
                    'status': 'standing',
                    'vis_state': 'seen',
                    'ground_z': det['ground_z']   # Puun tyven korkeus maanpintamallista
                }
                self.next_id += 1

    def update_visibility(self, norm_pts, sensor_xy, frame_idx, covered=None):
        """
        Tarkistaa tuoreesta skannauksesta jokaiselle vahvistetulle pystypuulle, pitäisikö sen näkyä.
        Päivittää luotettavuusluvun ja merkitsee kaadetuksi, kun näyttöä on riittävästi.
        norm_pts: kiinteän koordinaatiston (x, y) + korkeus maanpinnasta (z), VAIN nykyinen skannaus.
        covered:  azimuth_coverage()-taulukko; puut, joiden suuntaa viesti ei kattanut, ohitetaan.
        Palauttaa listan tässä skannauksessa kaadetuksi todetuista puista.
        """
        newly_felled = []
        to_delete = []
        if len(norm_pts) == 0:
            return newly_felled

        sx, sy = sensor_xy
        dx = norm_pts[:, 0] - sx
        dy = norm_pts[:, 1] - sy
        rng = np.hypot(dx, dy)
        az = np.arctan2(dy, dx)
        z = norm_pts[:, 2]

        stem_mask = (z >= VIS_Z_MIN) & (z <= VIS_Z_MAX)
        s_rng, s_az = rng[stem_mask], az[stem_mask]

        low_xy = norm_pts[(z >= STUMP_Z_MIN) & (z <= STUMP_Z_MAX), :2]
        low_kd = cKDTree(low_xy) if len(low_xy) > 0 else None

        for tid, t in self.trees.items():
            if t['status'] != 'standing':
                continue

            # Vahvistamattomat havainnot: poistetaan kohinana jos eivät toistu
            if t['hits'] < CONFIRM_HITS:
                if frame_idx - t['last_seen'] > NOISE_PRUNE_FRAMES:
                    to_delete.append(tid)
                continue

            d = math.hypot(t['x'] - sx, t['y'] - sy)
            if d < VIS_MIN_DIST or d > VIS_MAX_DIST:
                t['vis_state'] = 'out_of_view'
                continue

            r = self.tree_radius(t)
            az_t = math.atan2(t['y'] - sy, t['x'] - sx)
            if covered is not None:
                # Viestissä on vain osa kierroksesta: tätä suuntaa ei skannattu -> ei tietoa
                nb = len(covered)
                if not covered[int((az_t + math.pi) / (2 * math.pi) * nb) % nb]:
                    continue
            half_w = math.atan2(r + VIS_ANG_MARGIN_M, d)
            daz = np.abs((s_az - az_t + np.pi) % (2 * np.pi) - np.pi)
            w_rng = s_rng[daz <= half_w]

            n_near = int(np.count_nonzero(np.abs(w_rng - d) <= r + VIS_RANGE_TOL))
            n_closer = int(np.count_nonzero(w_rng < d - r - VIS_RANGE_TOL))

            if n_near >= VIS_MIN_POINTS:
                # Runko näkyy, vaikka ympyräsovitus ei tällä kertaa onnistunut
                t['vis_state'] = 'seen'
                t['logodds'] = min(LO_MAX, t['logodds'] + LO_HIT)
                t['stump_hits'] = max(0, t['stump_hits'] - 1)
                continue
            if n_closer >= VIS_MIN_POINTS:
                # Jokin on edessä -> ei tietoa puun olemassaolosta
                t['vis_state'] = 'occluded'
                continue

            # Säde kulki rungon kohdan läpi (tai osui kauemmas) -> puu puuttuu
            t['vis_state'] = 'missing'
            t['logodds'] -= LO_MISS

            if low_kd is not None and d >= STUMP_MIN_DIST:
                n_low = len(low_kd.query_ball_point([t['x'], t['y']], r + STUMP_RADIUS_MARGIN))
                if n_low >= STUMP_MIN_POINTS:
                    t['stump_hits'] += 1

            reason = None
            if t['stump_hits'] >= STUMP_CONFIRM and t['logodds'] <= LO_REMOVE_STUMP:
                reason = 'kanto havaittu'
            elif t['logodds'] <= LO_REMOVE:
                reason = 'runko puuttunut toistuvasti'

            if reason is not None:
                t['status'] = 'felled'
                t['felled_frame'] = frame_idx
                event = (tid, frame_idx, t['x'], t['y'], reason)
                self.felled_events.append(event)
                newly_felled.append(event)

        for tid in to_delete:
            del self.trees[tid]

        return newly_felled

    def get_metrics(self, center_xy, radius=SAMPLE_RADIUS, min_hits=CONFIRM_HITS):
        """Laskee pystypuuston runkoluvun (kpl/ha) ja pohjapinta-alan (m²/ha) koneen ympäriltä."""
        standing_in_plot = []
        for tid, tree in self.trees.items():
            if tree['status'] == 'standing' and tree['hits'] >= min_hits:
                dist = math.hypot(tree['x'] - center_xy[0], tree['y'] - center_xy[1])
                if dist <= radius:
                    avg_dbh = float(np.median(tree['dbh_list']))
                    ba = math.pi * ((avg_dbh / 2.0) ** 2)
                    standing_in_plot.append({
                        'id': tid,
                        'x': tree['x'],
                        'y': tree['y'],
                        'dbh_m': avg_dbh,
                        'ba_m2': ba
                    })

        area_m2 = math.pi * (radius ** 2)
        multiplier = 10000.0 / area_m2
        stems_ha = len(standing_in_plot) * multiplier
        ba_ha = sum(t['ba_m2'] for t in standing_in_plot) * multiplier
        return standing_in_plot, stems_ha, ba_ha


def voxel_downsample(pts, voxel):
    """Harventaa pistepilven: yksi piste jokaista voxel-kuutiota kohden."""
    if len(pts) == 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    keys -= keys.min(axis=0)
    span = keys.max(axis=0) + 1
    flat = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return pts[idx]


class GroundModel:
    """
    Maanpintamalli ruudukkona: jokaisen ruudun matalin piste, tyhjät ruudut täytetään lähimmästä
    ja tulos tasoitetaan 3x3-keskiarvolla. Rakennetaan kertymäkartasta, joten maanpinta on
    kattavampi kuin yhdestä skannauksesta. Korkeuden haku on suora taulukkohaku (O(1) per piste).
    """
    def __init__(self, pts_world, grid=None):
        self.grid = GROUND_GRID_M if grid is None else grid
        self.valid = False
        if len(pts_world) < 4:
            return
        self.x0 = float(pts_world[:, 0].min())
        self.y0 = float(pts_world[:, 1].min())
        ix = ((pts_world[:, 0] - self.x0) / self.grid).astype(np.int64)
        iy = ((pts_world[:, 1] - self.y0) / self.grid).astype(np.int64)
        self.nx, self.ny = int(ix.max()) + 1, int(iy.max()) + 1

        g = np.full(self.nx * self.ny, np.inf)
        np.minimum.at(g, ix * self.ny + iy, pts_world[:, 2])
        g = g.reshape(self.nx, self.ny)

        filled = np.isfinite(g)
        if filled.sum() < 4:
            return
        if not filled.all():
            fi = np.argwhere(filled)
            ei = np.argwhere(~filled)
            _, nn = cKDTree(fi).query(ei)
            g[~filled] = g[fi[nn, 0], fi[nn, 1]]

        pad = np.pad(g, 1, mode='edge')
        self.g = sum(pad[i:i + self.nx, j:j + self.ny] for i in range(3) for j in range(3)) / 9.0
        self.valid = True

    def ground_z(self, xy):
        """Maanpinnan korkeus annetuissa (x, y)-pisteissä."""
        xy = np.atleast_2d(xy)
        ix = np.clip(np.floor((xy[:, 0] - self.x0) / self.grid).astype(np.int64), 0, self.nx - 1)
        iy = np.clip(np.floor((xy[:, 1] - self.y0) / self.grid).astype(np.int64), 0, self.ny - 1)
        return self.g[ix, iy]

    def normalize(self, pts_world):
        """Palauttaa kopion, jossa z = korkeus maanpinnasta."""
        if not self.valid or len(pts_world) == 0:
            return pts_world.copy()
        norm = pts_world.copy()
        norm[:, 2] = pts_world[:, 2] - self.ground_z(pts_world[:, :2])
        return norm


def fit_circle_ransac(xy, sensor_xy, rng):
    """
    Robusti ympyräsovitus yhteen runkoleikkeeseen:
      1) RANSAC: arvotaan 3 pisteen ympyröitä, valitaan se jolla eniten inliereitä
         (sietää oksia, aluskasvillisuutta ja viereisen puun pisteitä),
      2) tarkennus geometrisella Gauss-Newtonilla inliereihin,
      3) tarkistukset: kaaren kattavuus ja keskipisteen on oltava pisteiden takana anturista katsoen.
    Palauttaa (xc, yc, r, rmse, kaari_astetta, n_inlier) tai None.
    """
    n = len(xy)
    if n < SLICE_MIN_POINTS:
        return None

    # Hypoteesit arvotaan ja pisteytetään enintään RANSAC_MAX_POINTS pisteen otoksella (nopeus),
    # lopulliset inlierit lasketaan kaikista pisteistä.
    sub = xy if n <= RANSAC_MAX_POINTS else xy[rng.choice(n, RANSAC_MAX_POINTS, replace=False)]
    idx = rng.integers(0, len(sub), size=(RANSAC_ITERS, 3))
    a, b, c = sub[idx[:, 0]], sub[idx[:, 1]], sub[idx[:, 2]]
    d = 2.0 * (a[:, 0] * (b[:, 1] - c[:, 1]) + b[:, 0] * (c[:, 1] - a[:, 1]) + c[:, 0] * (a[:, 1] - b[:, 1]))
    ok = np.abs(d) > 1e-9
    d = np.where(ok, d, 1.0)
    a2, b2, c2 = (a ** 2).sum(1), (b ** 2).sum(1), (c ** 2).sum(1)
    ux = (a2 * (b[:, 1] - c[:, 1]) + b2 * (c[:, 1] - a[:, 1]) + c2 * (a[:, 1] - b[:, 1])) / d
    uy = (a2 * (c[:, 0] - b[:, 0]) + b2 * (a[:, 0] - c[:, 0]) + c2 * (b[:, 0] - a[:, 0])) / d
    r = np.hypot(a[:, 0] - ux, a[:, 1] - uy)
    ok &= (r >= R_MIN) & (r <= R_MAX)
    if not np.any(ok):
        return None

    res = np.abs(np.hypot(sub[None, :, 0] - ux[:, None], sub[None, :, 1] - uy[:, None]) - r[:, None])
    score = np.where(ok, (res <= RANSAC_TOL).sum(axis=1), -1)
    best = int(np.argmax(score))
    inl = np.abs(np.hypot(xy[:, 0] - ux[best], xy[:, 1] - uy[best]) - r[best]) <= RANSAC_TOL
    if inl.sum() < SLICE_MIN_POINTS:
        return None

    # Geometrinen tarkennus (Gauss-Newton) inliereihin
    p = xy[inl]
    xc, yc, rr = ux[best], uy[best], r[best]
    for _ in range(3):
        dx, dy = p[:, 0] - xc, p[:, 1] - yc
        di = np.maximum(np.hypot(dx, dy), 1e-9)
        resid = di - rr
        J = np.empty((len(p), 3))
        J[:, 0], J[:, 1], J[:, 2] = -dx / di, -dy / di, -1.0
        try:
            step = np.linalg.solve(J.T @ J, -(J.T @ resid))
        except np.linalg.LinAlgError:
            return None
        xc, yc, rr = xc + step[0], yc + step[1], rr + step[2]
    if not (R_MIN <= rr <= R_MAX):
        return None
    resid = np.hypot(p[:, 0] - xc, p[:, 1] - yc) - rr
    rmse = float(np.sqrt(np.mean(resid ** 2)))

    # Keskipisteen pitää olla kauempana anturista kuin näkyvä pinta
    if math.hypot(xc - sensor_xy[0], yc - sensor_xy[1]) <= math.hypot(p[:, 0].mean() - sensor_xy[0], p[:, 1].mean() - sensor_xy[1]):
        return None

    # Kaaren kattavuus: 360° miinus suurin aukko pisteiden välillä
    ang = np.sort(np.arctan2(p[:, 1] - yc, p[:, 0] - xc))
    gaps = np.diff(np.concatenate((ang, [ang[0] + 2 * np.pi])))
    arc_deg = math.degrees(2 * np.pi - gaps.max())

    return xc, yc, rr, rmse, arc_deg, int(inl.sum())


def fit_stem_multislice(stem_pts, sensor_xy, rng):
    """
    Sovittaa ympyrän useaan päällekkäiseen leikkeeseen (STEM_Z_MIN..STEM_Z_MAX) ja yhdistää ne:
      - hylkää leikkeet, joiden keskipiste poikkeaa rungon akselista (suora tai kalteva viiva),
      - hylkää leikkeet, joiden säde poikkeaa selvästi mediaanista,
      - arvioi rinnankorkeusläpimitan kapenemismallista r(z) = a + b*z korkeudella 1.3 m.
    Palauttaa (x, y, r_1.3m, leikkeiden määrä) tai None.
    """
    edges = np.arange(STEM_Z_MIN, STEM_Z_MAX + 1e-6, SLICE_HEIGHT)
    rows = []
    z = stem_pts[:, 2]
    for z0, z1 in zip(edges[:-1], edges[1:]):
        sl = stem_pts[(z >= z0) & (z < z1), :2]
        fit = fit_circle_ransac(sl, sensor_xy, rng)
        if fit is None:
            continue
        xc, yc, rr, rmse, arc_deg, n_inl = fit
        if rmse > SLICE_MAX_RMSE or arc_deg < SLICE_MIN_ARC_DEG:
            continue
        rows.append((0.5 * (z0 + z1), xc, yc, rr, n_inl))

    if len(rows) < MIN_VALID_SLICES:
        return None
    arr = np.array(rows)
    zs, xs, ys, rs, ws = arr.T

    # 1) Säteen poikkeamat mediaanista
    keep = np.abs(rs - np.median(rs)) <= 0.3 * np.median(rs)
    # 2) Keskipisteiden poikkeama rungon akselista (sallii kallistuksen)
    if keep.sum() >= MIN_VALID_SLICES:
        zk = zs[keep]
        if np.ptp(zk) > 0.3:
            px = np.polyfit(zk, xs[keep], 1)
            py = np.polyfit(zk, ys[keep], 1)
            dev = np.hypot(xs - np.polyval(px, zs), ys - np.polyval(py, zs))
        else:
            dev = np.hypot(xs - np.median(xs[keep]), ys - np.median(ys[keep]))
        keep &= dev <= STEM_MAX_AXIS_DEV_M
    if keep.sum() < MIN_VALID_SLICES:
        return None
    zs, xs, ys, rs, ws = zs[keep], xs[keep], ys[keep], rs[keep], ws[keep]

    # Sijainti ja säde rinnankorkeudella
    if np.ptp(zs) >= 0.6:
        px = np.polyfit(zs, xs, 1, w=np.sqrt(ws))
        py = np.polyfit(zs, ys, 1, w=np.sqrt(ws))
        x_bh, y_bh = np.polyval(px, BREAST_HEIGHT), np.polyval(py, BREAST_HEIGHT)
        b, a = np.polyfit(zs, rs, 1, w=np.sqrt(ws))
        if TAPER_MIN <= b <= TAPER_MAX:
            r_bh = a + b * BREAST_HEIGHT
        else:
            r_bh = float(np.median(rs))
        r_bh = float(np.clip(r_bh, 0.8 * rs.min(), 1.2 * rs.max()))
    else:
        x_bh, y_bh, r_bh = float(np.median(xs)), float(np.median(ys)), float(np.median(rs))

    return float(x_bh), float(y_bh), r_bh, int(len(zs))


def detect_stems_multislice(norm_acc, sensor_xy, ground_model, rng, tree_map=None, round_idx=0):
    """
    Tunnistaa rungot paikallisesta kertymäkartasta (korkeusnormalisoitu, maailmakoordinaatit):
      1) siemenet: DBSCAN-ryhmät rinnankorkeuden leikkeestä,
      2) jokaiselle siemenelle RANSAC-ympyrä -> rungon likimääräinen keskipiste,
      3) rungon ympäriltä kaikki pisteet 0.5-2.5 m korkeudelta -> monileikesovitus.
    Nopeutus: jos siemen osuu jo vakiintuneeseen puuhun, täysi sovitus tehdään vain joka
    REFIT_EVERY. kierros (vuorotellen puun id:n mukaan); muilla kierroksilla palautetaan
    kevyt "puu on yhä paikallaan" -havainto.
    """
    z = norm_acc[:, 2]
    seed = norm_acc[(z >= SEED_Z_MIN) & (z <= SEED_Z_MAX)]
    if len(seed) < SEED_MIN_POINTS:
        return []

    # DBSCAN harvennetuille 2D-pisteille (yksi per SEED_VOXEL_M-ruutu), nimiöt takaisin kaikille
    cells = np.floor(seed[:, :2] / SEED_VOXEL_M).astype(np.int64)
    _, first_idx, inverse = np.unique(cells, axis=0, return_index=True, return_inverse=True)
    seed2d = seed[first_idx, :2]
    min_samples = max(3, SEED_MIN_POINTS // 2)
    labels_2d = DBSCAN(eps=SEED_EPS, min_samples=min_samples).fit(seed2d).labels_
    labels = labels_2d[inverse.ravel()]

    band = norm_acc[(z >= STEM_Z_MIN) & (z <= STEM_Z_MAX)]
    band_kd = cKDTree(band[:, :2])

    stable = []
    if tree_map is not None:
        stable = [(tid, t['x'], t['y']) for tid, t in tree_map.trees.items()
                  if t['status'] == 'standing' and len(t['dbh_list']) >= STABLE_ESTIMATES]
    stable_kd = cKDTree(np.array([(x, y) for _, x, y in stable])) if stable else None

    detections = []
    for label in np.unique(labels):
        if label == -1:
            continue
        c_pts = seed[labels == label]
        if len(c_pts) < SEED_MIN_POINTS:
            continue
        # Liian leveä ryhmä = pensas, seinä tai puuryhmä, ei yksittäinen runko
        if np.ptp(c_pts[:, 0]) > 1.2 or np.ptp(c_pts[:, 1]) > 1.2:
            continue

        # Vakiintunut puu: täysi sovitus vain vuorollaan
        if stable_kd is not None:
            cx, cy = c_pts[:, 0].mean(), c_pts[:, 1].mean()
            d, j = stable_kd.query([cx, cy])
            if d < 0.5:
                tid = stable[j][0]
                if (round_idx + tid) % REFIT_EVERY != 0:
                    detections.append({'keepalive': True, 'tid': tid})
                    continue

        seed_fit = fit_circle_ransac(c_pts[:, :2], sensor_xy, rng)
        if seed_fit is None:
            continue
        sx, sy, sr = seed_fit[0], seed_fit[1], seed_fit[2]
        if math.hypot(sx - sensor_xy[0], sy - sensor_xy[1]) > ROI_MAX_DIST:
            continue

        idx = band_kd.query_ball_point([sx, sy], sr + 0.25)
        if len(idx) < SLICE_MIN_POINTS * MIN_VALID_SLICES:
            continue
        stem = fit_stem_multislice(band[idx], sensor_xy, rng)
        if stem is None:
            continue
        x, y, r_bh, n_slices = stem

        tree_dist = math.hypot(x - sensor_xy[0], y - sensor_xy[1])
        dbh = 2.0 * r_bh
        if APPLY_BEAM_CORRECTION:
            beam_diam = INITIAL_BEAM_DIAM + 2.0 * tree_dist * math.tan(BEAM_DIVERGENCE_RAD / 2.0)
            dbh -= 0.5 * beam_diam
        dbh = max(0.05, dbh)
        gz = float(ground_model.ground_z([x, y])[0]) if ground_model.valid else 0.0
        detections.append({'x': x, 'y': y, 'dbh_m': dbh, 'n_slices': n_slices, 'ground_z': gz})

    return detections


class LocalAccumulator:
    """
    Paikallinen kertymäkartta: viimeisten ACCUM_WINDOW_S sekunnin skannaukset maailmakoordinaateissa.
    Kun kone liikkuu, rungot näkyvät eri suunnista ja leikkeisiin kertyy enemmän säteitä,
    mikä parantaa ympyräsovitusta selvästi yhteen skannaukseen verrattuna.
    """
    def __init__(self, window_s, voxel):
        self.window_s = window_s
        self.voxel = voxel
        self.scans = deque()   # (sim_t, pisteet)

    def add(self, sim_t, pts_world):
        self.scans.append((sim_t, voxel_downsample(pts_world, self.voxel)))
        while self.scans and sim_t - self.scans[0][0] > self.window_s:
            self.scans.popleft()

    def cloud(self):
        if not self.scans:
            return np.empty((0, 3))
        return voxel_downsample(np.vstack([s[1] for s in self.scans]), self.voxel)

    def __len__(self):
        return len(self.scans)


class RollingMetrics:
    """
    Tasoittaa runkoluku- ja pohjapinta-alaestimaatit liukuvalla aikaikkunalla ja pitää
    koko ajon keskiarvoa juoksevina summina (muisti ei kasva pitkässä ROS-ajossa).
    """
    def __init__(self, window_s):
        self.window_s = window_s
        self.samples = deque()   # (t, stems_ha, ba_ha, n_trees)
        self.t0 = None
        self.n = 0
        self.sum = np.zeros(3)
        self.sumsq = np.zeros(3)

    def add(self, t, stems_ha, ba_ha, n_trees):
        if self.t0 is None:
            self.t0 = t
        v = np.array([stems_ha, ba_ha, n_trees], dtype=float)
        self.samples.append((t, *v))
        while self.samples and t - self.samples[0][0] > self.window_s:
            self.samples.popleft()
        if t - self.t0 >= WARMUP_S:
            self.n += 1
            self.sum += v
            self.sumsq += v * v

    def window_stats(self):
        """(keskiarvot, keskihajonnat) järjestyksessä runkoluku, pohjapinta-ala, puita koealalla."""
        if not self.samples:
            return None
        arr = np.array([s[1:] for s in self.samples])
        return arr.mean(axis=0), arr.std(axis=0)

    def overall_stats(self):
        if self.n == 0:
            return None, 0
        mean = self.sum / self.n
        std = np.sqrt(np.maximum(self.sumsq / self.n - mean ** 2, 0.0))
        return (mean, std), self.n


def pointcloud2_to_xyz(msg):
    """
    Nopea PointCloud2 -> (N, 3) float64 -muunnos numpylla (ei Python-silmukkaa).
    Toimii sensor_msgs/PointCloud2-viestille tai mille tahansa oliolle, jolla on samat kentät.
    """
    datatypes = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}
    fields = {f.name: f for f in msg.fields}
    if not all(k in fields for k in ('x', 'y', 'z')):
        raise ValueError("PointCloud2-viestistä puuttuu x-, y- tai z-kenttä")
    endian = '>' if msg.is_bigendian else '<'
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [endian + datatypes[fields[k].datatype] for k in ('x', 'y', 'z')],
        'offsets': [fields[k].offset for k in ('x', 'y', 'z')],
        'itemsize': msg.point_step,
    })
    buf = memoryview(msg.data).cast('B') if not isinstance(msg.data, (bytes, bytearray)) else msg.data
    if msg.height <= 1 or msg.row_step == msg.width * msg.point_step:
        arr = np.frombuffer(buf, dtype=dtype, count=msg.width * msg.height)
    else:
        raw = np.frombuffer(buf, dtype=np.uint8).reshape(msg.height, msg.row_step)[:, :msg.width * msg.point_step]
        arr = np.frombuffer(np.ascontiguousarray(raw).tobytes(), dtype=dtype)
    xyz = np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)
    return xyz[np.isfinite(xyz).all(axis=1)]


def transform_to_matrix(tx, ty, tz, qx, qy, qz, qw):
    """Siirto + kvaternio -> 4 x 4 homogeeninen muunnosmatriisi."""
    n = qx * qx + qy * qy + qz * qz + qw * qw
    s = 2.0 / n if n > 0 else 0.0
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return np.array([
        [1.0 - (yy + zz), xy - wz, xz + wy, tx],
        [xy + wz, 1.0 - (xx + zz), yz - wx, ty],
        [xz - wy, yz + wx, 1.0 - (xx + yy), tz],
        [0.0, 0.0, 0.0, 1.0],
    ])


def azimuth_coverage(pts_world, sensor_xy):
    """Mitkä COVERAGE_BIN_DEG-asteen suuntasektorit (anturista katsoen) ovat mukana skannauksessa."""
    nbins = int(round(360.0 / COVERAGE_BIN_DEG))
    if len(pts_world) == 0:
        return np.zeros(nbins, dtype=bool)
    az = np.arctan2(pts_world[:, 1] - sensor_xy[1], pts_world[:, 0] - sensor_xy[0])
    b = ((az + np.pi) / (2 * np.pi) * nbins).astype(np.int64) % nbins
    return np.bincount(b, minlength=nbins) >= COVERAGE_MIN_POINTS


class ForestDensityEstimator:
    """
    Koko käsittelyketju yhden LiDAR-viestin kerrallaan. ROS-solmu kutsuu process()-metodia
    jokaiselle PointCloud2-viestille.
    """
    def __init__(self, seed=0):
        self.tree_map = GlobalTreeMap()
        self.metrics = RollingMetrics(METRIC_WINDOW_S)
        self.accumulator = LocalAccumulator(ACCUM_WINDOW_S, ACCUM_VOXEL_M)
        self.ground_model = None
        self.rng = np.random.default_rng(seed)
        self.frame = 0
        self.last_detect_t = None
        self.detect_rounds = 0
        self.detect_time_s = 0.0
        self.sensor_xyz = (0.0, 0.0, 0.0)

    def ground_z_at_sensor(self):
        sx, sy, sz = self.sensor_xyz
        if self.ground_model is not None and self.ground_model.valid:
            return float(self.ground_model.ground_z([sx, sy])[0])
        return sz - LIDAR_HEIGHT_M

    def process(self, local_xyz, sensor_to_fixed, stamp_s):
        """
        local_xyz:        (N, 3) pisteet anturin koordinaatistossa
        sensor_to_fixed:  4 x 4 matriisi anturi -> kiinteä koordinaatisto (esim. map)
        stamp_s:          viestin aikaleima sekunteina
        Palauttaa dictin: felled (lista kaatotapahtumista), detected (bool), stems_ha, ba_ha, n_in_plot.
        """
        import time as _time
        self.frame += 1
        R, t = sensor_to_fixed[:3, :3], sensor_to_fixed[:3, 3]
        self.sensor_xyz = (float(t[0]), float(t[1]), float(t[2]))
        sensor_xy = self.sensor_xyz[:2]

        # 1) Tunnistusalue anturin koordinaatistossa -> kiinteä koordinaatisto
        d = np.hypot(local_xyz[:, 0], local_xyz[:, 1])
        roi = local_xyz[(d >= ROI_MIN_DIST) & (d <= ROI_MAX_DIST) & (local_xyz[:, 2] <= ROI_MAX_Z_LOCAL)]
        scan_world = roi @ R.T + t if len(roi) else np.empty((0, 3))
        self.accumulator.add(stamp_s, scan_world)

        # 2) Runkotunnistus kertymäkartasta DETECT_PERIOD_S välein
        detected = False
        if self.ground_model is None or self.last_detect_t is None or stamp_s - self.last_detect_t >= DETECT_PERIOD_S \
                or stamp_s < self.last_detect_t:   # aikaleima hyppäsi taaksepäin (simulaatio käynnistetty uudelleen)
            t0 = _time.time()
            cloud = self.accumulator.cloud()
            gm = GroundModel(cloud)
            if gm.valid:
                self.ground_model = gm
                dets = detect_stems_multislice(gm.normalize(cloud), sensor_xy, gm, self.rng,
                                               self.tree_map, self.detect_rounds)
                self.tree_map.update(dets, self.frame)
                detected = True
            self.last_detect_t = stamp_s
            self.detect_rounds += 1
            self.detect_time_s += _time.time() - t0

        # 3) Kaadon tunnistus tuoreesta skannauksesta (vain viestin kattamat suunnat)
        felled = []
        if self.ground_model is not None and self.ground_model.valid and len(scan_world):
            covered = azimuth_coverage(scan_world, sensor_xy)
            felled = self.tree_map.update_visibility(self.ground_model.normalize(scan_world), sensor_xy,
                                                     self.frame, covered)

        # 4) Koealan tunnukset
        in_plot, stems_ha, ba_ha = self.tree_map.get_metrics(sensor_xy, SAMPLE_RADIUS)
        self.metrics.add(stamp_s, stems_ha, ba_ha, len(in_plot))
        return {'felled': felled, 'detected': detected, 'stems_ha': stems_ha, 'ba_ha': ba_ha,
                'n_in_plot': len(in_plot)}

    def avg_detect_ms(self):
        return 1000.0 * self.detect_time_s / max(1, self.detect_rounds)
