"""Deterministic adult recipes. The render-time generator does not need MPFB."""
from hashlib import sha256
from random import Random

SCHEMA = "disasterworld.makehuman/1"

# Only full outfits with long trousers, closed shoes and compatible game rig weights.
# Each range is the entire printed upper garment from the stock OBJ, in zero-based
# vertex order. The shirt receives a separate, unprinted fabric shader.
PLAIN = {
    "female_casualsuit01": range(1311),
    "male_casualsuit02": range(886, 2136),
    "male_casualsuit04": range(810),
    "male_casualsuit06": range(2822),
}
SHIRTS = ("3a4f67", "455464", "1e3537", "684841", "8e4140", "79393f",
          "864f32", "b48a4f", "50634b", "376659", "446482", "916775",
          "6c5969", "c3bda8", "96998b", "3b3d43", "4e5276", "4e6175")
# Multiply texture colors in linear space, leaving seam and wear variation intact.
HUES = ((.46,.54,.77), (.54,.63,.54), (.53,.46,.41), (.49,.49,.49),
        (.91,.70,.66), (.98,.94,.89), (.34,.38,.45), (.38,.60,.55),
        (1.06,.68,.50), (.83,.9,1.04), (1.07,.9,.73), (.56,.37,.42))


def recipe(seed, index):
    """Index is one based. Changing batch boundaries or count preserves identities."""
    key = sha256(f"{SCHEMA}/{seed}/{index}".encode()).digest()
    actor_seed = int.from_bytes(key[:8], "big")
    rng = Random(actor_seed)
    choice = rng.choice
    def varied(a, b):
        return round(rng.uniform(a, b), 5)

    def tint(rgb, lo=.91, hi=1.04):
        scale = varied(lo, hi)
        return [round(x * scale, 4) for x in rgb]

    # Offset the alternating rigs by the cast seed. Independent RNG streams
    # prevent an extra person from changing existing identities.
    female = bool((index + seed) % 2)
    adult = "female" if female else "male"
    # MPFB age is normalized. Keep every sample in its adult range.
    age = varied(.48, .87)
    cohort = "young" if age < .57 else "middleage" if age < .72 else "old"
    # These labels come from the three MPFB base shape controls and texture sets.
    axes = ("asian", "caucasian", "african")
    weights = [rng.uniform(.06, .31) for _ in axes]
    dominant = rng.randrange(len(axes))
    weights[dominant] = rng.uniform(.46, 1.37)
    macro = dict(age=age, gender=varied(.025,.14) if female else varied(.86,.985),
                 weight=varied(.33,.75), height=varied(.425,.62), muscle=varied(.32,.72),
                 proportions=varied(.36,.64), race=dict(zip(axes, (v / sum(weights) for v in weights))))
    skin = "_".join((cohort, axes[dominant], adult))
    complexion = tint(choice(((1.,.92,.87), (1.,.99,.99), (.99,.89,.8), (.98,.93,.925))),
                      .77 if dominant==2 else .55, 1.2 if dominant==2 else .97)
    facial = {}
    for shape, limit in (("chin-width",.34), ("chin-height",.19), ("nose-scale-horiz",.32),
                         ("nose-scale-depth",.30), ("mouth-scale-horiz",.27),
                         ("head-scale-horiz",.12), ("head-scale-vert",.1),
                         ("cheek-bones",.18)):
        amount = varied(-limit,limit)
        suffix = "-decr" if amount < 0 else "-incr"
        for side in (("l-","r-") if shape.startswith("cheek") else ("",)):
            facial[side+shape+suffix] = abs(amount)
    facial[choice(("head-round","head-square"))] = varied(.025,.26)
    hair = choice(("short03", "ponytail01", "braid01", "short02", "afro01", "ponytail01")
                  if female else ("short01","short02","short04","afro01","short04"))
    hair_tint = tint(choice(((1.,.83,.69), (.74,.8,.86), (.33,.32,.34), (1.,.92,.86))),
                     1.13 if cohort=="old" else .58, 1.98 if cohort=="old" else 1.14)
    cuts = ["male_casualsuit01", "male_casualsuit02", "male_casualsuit03",
            "male_casualsuit05", "male_casualsuit06", "male_worksuit01", "male_casualsuit05"]
    cuts += ["female_casualsuit01"] * 3 if female else ["male_casualsuit04"] * 2 + ["male_elegantsuit01"]
    outfit = choice(cuts)
    formal = outfit == "male_elegantsuit01"
    shoe = choice(("shoes01","shoes04") if formal else ("shoes01","shoes02","shoes04","shoes05","shoes06"))
    dye = choice(SHIRTS) if outfit in PLAIN else None
    return dict(name=f"Adult{index:04d}", seed=actor_seed, macro=macro,
                face=facial, skin=skin, complexion=complexion, hair=hair, hair_tint=hair_tint,
                eyebrows=f"eyebrow{rng.randint(1,12):03d}", outfit=outfit, shoes=shoe,
                shirt=dye, fabric_tint=tint(choice(HUES)), shoe_tint=tint(choice(HUES)))
