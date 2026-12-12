# References

Papers and software the solver builds on, grouped by where they are used. DOIs were checked against
Crossref and arXiv IDs against arXiv on 2026-12-12. Details of how each idea is applied: `docs/ALGO.md`.

## Phase 1: no-fit polygon and bottom-left-fill

| What we use | Reference | Link |
|---|---|---|
| NFP bottom-left-fill placement, piece orderings and rotations tried as a portfolio | E. K. Burke, R. S. R. Hellier, G. Kendall, G. Whitwell. *A new bottom-left-fill heuristic algorithm for the two-dimensional irregular packing problem.* Operations Research 54(3):587–601, 2006. | [doi:10.1287/opre.1060.0293](https://doi.org/10.1287/opre.1060.0293) |
| No-fit polygon generation (we build it as a Minkowski sum) | E. K. Burke, R. S. R. Hellier, G. Kendall, G. Whitwell. *Complete and robust no-fit polygon generation for the irregular stock cutting problem.* European Journal of Operational Research 179(1):27–49, 2007. | [doi:10.1016/j.ejor.2006.03.011](https://doi.org/10.1016/j.ejor.2006.03.011) |
| Geometry of nesting: NFP, Minkowski sums, overlap tests | J. A. Bennell, J. F. Oliveira. *The geometry of nesting problems: a tutorial.* European Journal of Operational Research 184(2):397–415, 2008. | [doi:10.1016/j.ejor.2006.11.038](https://doi.org/10.1016/j.ejor.2006.11.038) |

## Phase 2: strip shrinking and overlap minimisation (guided local search)

| What we use | Reference | Link |
|---|---|---|
| Main model for phase 2: strip-shrink exploration, overlap proxy (eq. 5–7), GLS pair weights (Alg. 8) | J. Gardeyn, G. Vanden Berghe, T. Wauters. *An open-source heuristic to reboot 2D nesting research* (sparrow). arXiv, 2025. | [arXiv:2509.13329](https://arxiv.org/abs/2509.13329) · code [JeroenGar/sparrow](https://github.com/JeroenGar/sparrow) |
| Pole-based collision detection and overlap proxy | J. Gardeyn, G. Vanden Berghe, T. Wauters. *Decoupling geometry from optimization in 2D irregular cutting and packing problems: an open-source collision detection engine* (jagua-rs). INFORMS Journal on Computing, 2026. | [doi:10.1287/ijoc.2024.1025](https://doi.org/10.1287/ijoc.2024.1025) · [arXiv:2508.08341](https://arxiv.org/abs/2508.08341) · code [JeroenGar/jagua-rs](https://github.com/JeroenGar/jagua-rs) |
| Guided local search (penalty weights on features) | C. Voudouris, E. Tsang. *Guided local search and its application to the traveling salesman problem.* European Journal of Operational Research 113(2):469–499, 1999. | [doi:10.1016/S0377-2217(98)00099-X](https://doi.org/10.1016/S0377-2217(98)00099-X) |
| Overlap minimisation with moves along one axis | J. Egeblad, B. K. Nielsen, A. Odgaard. *Fast neighborhood search for two- and three-dimensional nesting problems.* European Journal of Operational Research 183(3):1249–1266, 2007. | [doi:10.1016/j.ejor.2005.11.063](https://doi.org/10.1016/j.ejor.2005.11.063) |
| GLS for overlap minimisation in strip packing | S. Umetani, M. Yagiura, S. Imahori, T. Imamichi, K. Nonobe, T. Ibaraki. *Solving the irregular strip packing problem via guided local search for overlap minimization.* International Transactions in Operational Research 16(6):661–683, 2009. | [doi:10.1111/j.1475-3995.2009.00707.x](https://doi.org/10.1111/j.1475-3995.2009.00707.x) |
| Position search by coordinate descent | I. Loshchilov, M. Schoenauer, M. Sebag. *Adaptive coordinate descent.* Proc. GECCO 2011, pp. 885–892. | [doi:10.1145/2001576.2001697](https://doi.org/10.1145/2001576.2001697) |

## Geometry tools

| What we use | Reference | Link |
|---|---|---|
| Poles of inaccessibility (inscribed circles) for fast collision checks | V. Agafonkin. *polylabel: a fast algorithm for finding the pole of inaccessibility of a polygon.* Mapbox, 2016. | [mapbox/polylabel](https://github.com/mapbox/polylabel) |
| Offsetting (the 0.5 mm gap inflation), Minkowski sums, boolean operations | A. Johnson. *Clipper2: polygon clipping and offsetting library* (Boost Software License 1.0), version 1.5.4 in `solver/third_party/`. | [AngusJohnson/Clipper2](https://github.com/AngusJohnson/Clipper2) |

## Read for comparison, not used directly

| Reference | Link |
|---|---|
| T. Imamichi, M. Yagiura, H. Nagamochi. *An iterated local search algorithm based on nonlinear programming for the irregular strip packing problem.* Discrete Optimization 6(4):345–361, 2009. | [doi:10.1016/j.disopt.2009.04.002](https://doi.org/10.1016/j.disopt.2009.04.002) |
| S. C. H. Leung, Y. Lin, D. Zhang. *Extended local search algorithm based on nonlinear programming for two-dimensional irregular strip packing problem.* Computers & Operations Research 39(3):678–686, 2012. | [doi:10.1016/j.cor.2011.05.025](https://doi.org/10.1016/j.cor.2011.05.025) |
| A. Elkeran. *A new approach for sheet nesting problem using guided cuckoo search and pairwise clustering.* European Journal of Operational Research 231(3):757–769, 2013. | [doi:10.1016/j.ejor.2013.06.020](https://doi.org/10.1016/j.ejor.2013.06.020) |
| A. M. Gomes, J. F. Oliveira. *Solving irregular strip packing problems by hybridising simulated annealing and linear programming.* European Journal of Operational Research 171(3):811–829, 2006. | [doi:10.1016/j.ejor.2004.09.008](https://doi.org/10.1016/j.ejor.2004.09.008) |

No code from these papers or from sparrow/jagua-rs is copied into the solver; the ideas are
reimplemented in C++. Third-party code actually shipped is listed in `THIRD_PARTY.md`.
