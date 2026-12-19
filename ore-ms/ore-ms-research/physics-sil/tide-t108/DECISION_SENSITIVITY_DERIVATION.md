# Sensitivity of the frozen T107 action ranking

Write r for route indices remaining, p for the previous stride, dₐ for
min(a,r), fₐ for the indicator a≥r, and λ for 1 or .8 according to
current pose availability. The frozen normalized support curve
S(0..3) is (0, 1, .941748, .889320). Let q₁ be next-tick expected
squared transmission and Δ=q₆−q₀ the signed lookahead change. The
action margin from the frozen implementation is

```
U(a)−U(b) = .32(d_a−d_b) + .40(f_a−f_b)
          + 1.6 λ [S(a)−S(b)] q_1 + .12(b−a) Δ
          − .04 (|a−p|−|b−p|)
```

The time charge .025 cancels because every action consumes one tick.
Progress rewards distance in route indices and completion rewards
reaching the cap. Next-tick quality weights the clean geometric-support
curve. Positive clearing benefits smaller labels through the signed
lookahead term. The switch charge is bounded by .04|a−b| in either
direction. The hold budget can only remove stride 0.

Each quality is an expectation of squared transmission, hence lies in
[0,1] and Δ lies in [−1,1]. This conservative outer box contains the
L1-supported tuples, without requiring that all corner combinations are
physically realizable.

| Indices remaining | Minimum U(3)−U(0) | Minimum U(3)−U(1) | Minimum U(3)−U(2) |
| --- | ---: | ---: | ---: |
| 4 or more | +.48000 | +.14291 | +.07612 |
| 3 | +.88000 | +.54291 | +.47612 |
| 2 | +.56000 | +.22291 | −.24388 |
| 1 | +.24000 | −.49709 | −.24388 |

For r≥4, stride 3 dominates even at the most favorable outer-box
coordinates for a slower action. At r=3, its completion bonus
increases the margin. At r=2, labels 2 and 3 may swap, but both
advance two indices to the identical terminal observation. At r=1,
all positive labels reach that same terminal view. Thus maximum
**effective progress** is a global property of this rule over the
frozen admissible state space. Terminal labels and their switch costs
can depend on quality. Those choices cannot alter the acquisition.
T107's stride-3 path finished from r=3 and never used the terminal
label exceptions.

To displace stride 3 while r≥4, solve the margin for either optical
coordinate, giving the slower action the best possible switch term
and localization multiplier. Even at the impossible best-case
clearing limit Δ=1, stride 2 needs q₁≥1.9074 and stride 1 needs
q₁≥1.8070. At their best supported q₁, the clearing change needed to
tie is at least +1.6343 for stride 2, +1.5955 for stride 1 and
+2.3333 for hold. No increase in q₁ favors hold against stride 3.
These are optimistic tie thresholds; a tie still favors the larger
stride in the frozen code.

For the 320 archived N3 decisions, the actual minimum winning margin
was .200687. The largest N2-to-N3 perturbation of any action score
was .005807. The analytic result is stronger than this observed
separation. Even perfect prediction confined to the same quality
range cannot change effective progress for this utility.

The bounded checker compared the affine derivation against frozen
code at 15,360 corner states and 69,120 pairwise margins. It also
checked actual capped winners, with no slower effective advance.
[Machine results](results.json) · [Frozen T107 utility](../tide-t107/PROTOCOL.md)
