> **Idioma:** [English](../diagnosis_notes.md) | **Català**

# Anàlisi i Notes del Drone

## 

- S’ha analitzat la FC amb el programa QGroundControl per veure quins programes de codi obert es feien servir anteriorment (Ardupilot, Chivy).  
- ArduDec (software més senzill que QGroundControl).

## Components i Especificacions

- **FC:** Pixhawk 4 (amb IMU, baròmetre i brúixola integrada).  
- **ESC:** Dshot 600\.  
- **Motors:** NIN 1404 II 2750 KV.  
- **Hèlices:** Hèlix 4024 (amb petits cops, però utilitzables).  
- **Càmera i Antena:** Antena FX nano 46 (antena de càmera, no té VTX explicita).  
- **GPS:** Sense GPS (té port de cable sol per a GPS / Serial 4/5).  
- **PMB:** No necessària / no en té (la FC es connecta directament amb l'ESC; la línia POWER aniria a la PMB).

## Connexions i Mapeig

- **Distribució dels pins (Pixhawk 4 cap a ESC):**  
  - Pin 1 Pixhawk \-\> Pin 1 ESC  
  - Pin 2 Pixhawk \-\> Pin 2 ESC  
  - Pin 3 Pixhawk \-\> Pin 4 ESC  
  - Pin 4 Pixhawk \-\> Pin 3 ESC  
- **Antena de Comandament / Emissor:** Es vol connectar amb l'emissor; antena connectada a la FC (Ports 4 TBS / 5 ELRS).  
- **Cables desconnectats:** Cable negre desconnectat per verificar.

## Proves i Observacions

- **Alimentació (LiPo):** En connectar la bateria LiPo, si deixa de sonar, el comportament és correcte.  
- **Test de Motors (provats 1 a 1):**  
  - Dreta superior: Funciona (A)  
  - Dreta inferior: Funciona (B)  
  - Esquerra inferior: NO funciona (C)  
  - Esquerra superior / Dreta superior: Funciona (D)  
- **Estat dels Sensors:**  
  - IMU: Funciona correctament.  
  - Baròmetre: Funciona correctament.  
  - Brúixola: Integrada i detectada.  
  - Detecta pitch, yaw ni roll actualment.  
  - L’altímetre funciona  
- 
