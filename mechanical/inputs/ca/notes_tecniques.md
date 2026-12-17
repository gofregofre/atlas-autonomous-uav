> **Idioma:** [English](../technical_notes.md) | **Català**

# Notes tècniques a tenir en compte (Projecte ATLAS · Lil-Hopper)

1. **Singularitat a l'encastament (Ansys).** El pic de Von Mises a la cantonada del suport fix creix
   sense límit quan refines la malla: és un artefacte numèric (condició de contorn ideal + cantonada viva),
   no una tensió real. Què fer: estudi de convergència (≥3 malles), llegir tensions una mica lluny de
   l'encastament o en una zona on convergeixin, i comparar amb l'analític σ = M·c/I.
2. **Cas de càrrega real en freestyle.** L'enunciat demana aplicar l'empenta màxima del motor (estàtic),
   però els braços de freestyle fallen per impactes. Cal dir-ho com a limitació i proposar com a treball
   futur una anàlisi d'impacte/caiguda o un factor dinàmic justificat.
3. **Compatibilitat FC–firmware.** PX4 i ArduPilot suporten la Pixhawk 4 (docs PX4). Que Betaflight la
   suporti NO està verificat: comprovar-ho abans de triar freestyle amb la FC actual.
