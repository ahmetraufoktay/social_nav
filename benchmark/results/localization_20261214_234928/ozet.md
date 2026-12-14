# AMCL / lifelong SLAM konumlama karsilastirmasi

Hata: robot hareket halindeyken gercek konuma uzaklik. Kayip: hata > 0.3 m.

| Ortam | Yontem | Kayit | Ort. hata (cm) | En kotu kayit (cm) | Maks (cm) | Aci (derece) | Kayip (%) | CPU (%) | RAM (MB) |
|---|---|---|---|---|---|---|---|---|---|
| insansiz | AMCL (varsayılan) | 4 | 11.3 | 14.0 | 48.4 | 1.12 | 1.6 | 7 | 95 |
| insansiz | AMCL (ayarlı) | 4 | 1.8 | 2.6 | 6.3 | 0.18 | 0.0 | 8 | 95 |
| insansiz | Lifelong SLAM | 4 | 2.1 | 3.0 | 6.0 | 0.15 | 0.0 | 15 | 93 |
| insanli | AMCL (varsayılan) | 4 | 11.4 | 14.1 | 43.9 | 1.16 | 3.2 | 6 | 96 |
| insanli | AMCL (ayarlı) | 4 | 1.7 | 2.6 | 5.1 | 0.19 | 0.0 | 7 | 95 |
| insanli | Lifelong SLAM | 4 | 1.5 | 2.3 | 4.6 | 0.15 | 0.0 | 16 | 94 |

| Karsilastirma (tum kayitlar) | Daha iyi oldugu kayit | Ort. fark (cm) | p |
|---|---|---|---|
| Lifelong SLAM - AMCL (varsayılan) | 8/8 | -9.6 | 0.008 |
| Lifelong SLAM - AMCL (ayarlı) | 4/8 | +0.1 | 0.945 |

p: Wilcoxon isaretli sira testi. Iki karsilastirma yapildigi icin anlamlilik siniri 0.05 / 2 = 0.025.
