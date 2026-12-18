/**************  Bibliothèques nécessaires pour le projet **************/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BME280.h>
#include <Adafruit_CCS811.h>
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/**************  Connexion au réseau **************/

const char* ssid = "Pixel9";
const char* password = "Pixel9jeremie";
const char* mqtt_server = "mqtt.ci-ciad.utbm.fr";
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = "";
const char* MQTT_PASS = "";

/*************** Topic connexion node red ***************/

const char* TOPIC_MESURES = "qualite-air/mesures";
const char* TOPIC_ETAT = "qualite-air/etat";
const char* TOPIC_PRESENCE = "qualite-air/presence";
const char* TOPIC_MESSAGE = "qualite-air/message";
const char* TOPIC_CMD = "qualite-air/commandes";
const char* TOPIC_BUZZER = "qualite-air/buzzer";
const char* TOPIC_LED_TD = "esp32/ledANDRE";
const char* TOPIC_LED = "qualite-air/led";

/*************** Définition des pins ***************/

constexpr int PIN_LED = 18, NB_LED = 8;
constexpr int PIN_SDA = 21, PIN_SCL = 22, PIN_PIR = 27;
constexpr int PIN_BUZZER = 25, PIN_FAN = 26, PIN_BOUTON_BUZZER = 33;
constexpr int CANAL_BUZZER = 0, CANAL_FAN = 2;

/*************** Définition des variables ***************/

constexpr uint32_t PIR_CHAUFFE = 30000;
constexpr uint32_t PIR_OCCUPATION = 600000;
constexpr uint32_t PERIME = 15000;
constexpr uint32_t PERIODE_MQTT = 5000;
constexpr uint32_t PERIODE_PAGE = 4000;
constexpr uint32_t DELAI_SILENCE = 3600000;
constexpr uint32_t ANTI_REBOND_BOUTON = 50;

/*************** Définition des objets ***************/

Adafruit_NeoPixel strip(NB_LED, PIN_LED, NEO_GRB + NEO_KHZ800);
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_BME280 bme;
Adafruit_CCS811 ccs;
WiFiClient espClientANDRE;
PubSubClient clientANDRE(espClientANDRE);

#if ARDUINOJSON_VERSION_MAJOR >= 7
#define JSON_DOC(nom) JsonDocument nom
#else
#define JSON_DOC(nom) StaticJsonDocument<768> nom
#endif


/*************** Définition des variables ***************/


bool oledOk = false, bmeOk = false, ccsOk = false;
bool buzzerOk = false, fanOk = false;
bool modeAuto = true, ventiloOn = false;

bool silence = false;
uint32_t debutSilence = 0;

bool boutonPrec = HIGH;
bool boutonStable = HIGH;
uint32_t changementBouton = 0;

uint8_t bhAddr = 0;
float temp = NAN, hum = NAN, pres = NAN, lux = NAN;
int co2 = 0, tvoc = 0;
bool bmeValide = false, ccsValide = false;
uint32_t dernierBme = 0, dernierCcs = 0;

bool pirPret = false, pirHaut = false, occupee = false;
uint32_t debutPir = 0, dernierMouvement = 0;
bool mouvementAPublier = false;

bool ledsActives = true;
bool effetLedActif = false, effetLedChenillard = false;
uint8_t effetLedR = 0, effetLedG = 0, effetLedB = 255;
uint32_t debutEffetLed = 0, dureeEffetLed = 2500;

bool pageGaz = false;
char ligne1[22] = "", ligne2[22] = "";
bool messageActif = false;
uint32_t debutMessage = 0;

char mqttId[40];
bool wifiAvant = false, essaiMqttFait = false;
bool premiereMesure = true, etatAEnvoyer = true;
uint32_t tEssai = 0, tMesures = 0, tEtat = 0, tDiagnostic = 0;
uint32_t tCcs = 0, tCapteurs = 0, tSerie = 0;
uint32_t tLed = 0, tOled = 0, tPage = 0;
int qualitePrecedente = -2;

constexpr size_t MAX_NOTES = 64;
struct Note {
  uint16_t frequence;
  uint16_t duree;
};

Note notes[MAX_NOTES];
size_t nbNotes = 0, indiceNote = 0;
bool sonActif = false, sonAutomatique = false;
uint32_t debutNote = 0;

// Séquence mémorisée séparément pour pouvoir rejouer l'alarme en boucle.
Note notesAlarme[MAX_NOTES];
size_t nbNotesAlarme = 0;
bool alarmeRougeActive = false;

constexpr int toccata[] = {
  880,32, 784,32, 880,2, 0,8, 784,16, 698,16, 659,16, 587,16,
  554,4, 587,2, 0,4,
  440,32, 392,32, 440,2, 0,8, 330,8, 349,8, 277,8, 294,2, 0,4,
  220,32, 196,32, 220,2, 0,8, 165,8, 175,8, 139,8, 147,2, 0,4,
  139,16, 165,16, 196,16, 233,16, 277,16, 330,16, 392,16, 466,16,
  554,16, 659,16, 784,16, 466,16, 554,-2,
  147,16, 175,16, 220,16, 294,16, 349,16, 440,16, 587,1, 0,2
};


/******************** Buzzer ********************/


void arreterSon() {
  if (buzzerOk) ledcWriteTone(PIN_BUZZER, 0);
  sonActif = false;
  sonAutomatique = false;
}


bool chargerNotesDans(const char* texte, Note* destination, size_t& nombre) {
  if (!texte || !*texte || !destination) return false;

  Note tmp[MAX_NOTES];
  size_t n = 0;

  while (*texte) {
    if (n >= MAX_NOTES) return false;

    char* fin = nullptr;
    long f = strtol(texte, &fin, 10);
    if (fin == texte || *fin != ',' || f < 0 || f > 20000) return false;
    texte = fin + 1;

    long d = strtol(texte, &fin, 10);
    if (fin == texte || d < 1 || d > 5000) return false;

    tmp[n++] = {
      static_cast<uint16_t>(f),
      static_cast<uint16_t>(d)
    };

    if (*fin == '\0') break;
    if (*fin != ';') return false;
    texte = fin + 1;
  }

  if (n == 0) return false;
  memcpy(destination, tmp, n * sizeof(Note));
  nombre = n;
  return true;
}


bool chargerNotes(const char* texte) {
  return chargerNotesDans(texte, notes, nbNotes);
}


void chargerToccata() {
  nbNotes = sizeof(toccata) / sizeof(toccata[0]) / 2;

  for (size_t i = 0; i < nbNotes; ++i) {
    int div = toccata[2 * i + 1];
    int duree = 4000 / abs(div);
    if (div < 0) duree = duree * 3 / 2;

    notes[i] = {
      static_cast<uint16_t>(toccata[2 * i]),
      static_cast<uint16_t>(duree)
    };
  }
}


void demarrerSequence(Note* sequence, size_t nombre, bool automatique, uint32_t now) {
  if (!buzzerOk || !sequence || nombre == 0) return;

  memcpy(notes, sequence, nombre * sizeof(Note));
  nbNotes = nombre;
  indiceNote = 0;
  sonActif = true;
  sonAutomatique = automatique;
  debutNote = now;
  ledcWriteTone(PIN_BUZZER, notes[0].frequence);
}


void majBuzzer(uint32_t now) {
  if (silence && now - debutSilence >= DELAI_SILENCE) {
    silence = false;
    etatAEnvoyer = true;
    Serial.println("[Buzzer] Fin automatique du silence.");
  }

  // L'alarme reste active uniquement tant que la qualité est mauvaise.
  if (alarmeRougeActive && niveauAir(now) != 2) {
    alarmeRougeActive = false;
    if (sonAutomatique) arreterSon();
    Serial.println("[Buzzer] Alarme arrêtée : l'air n'est plus mauvais.");
  }

  // Si le silence est actif, aucune alarme automatique ne doit redémarrer.
  if (alarmeRougeActive && silence && sonAutomatique) {
    arreterSon();
  }

  // Quand une séquence d'alarme se termine, elle recommence.
  if (alarmeRougeActive && !silence && !sonActif && nbNotesAlarme > 0) {
    demarrerSequence(notesAlarme, nbNotesAlarme, true, now);
    Serial.println("[Buzzer] Nouvelle répétition de l'alarme.");
    return;
  }

  if (!sonActif || nbNotes == 0) return;
  if (now - debutNote < notes[indiceNote].duree) return;

  ++indiceNote;
  if (indiceNote >= nbNotes) {
    arreterSon();
    return;
  }

  debutNote = now;
  ledcWriteTone(PIN_BUZZER, notes[indiceNote].frequence);
}


/********************** Capteurs *******************************/


bool initBH1750(uint8_t adresse) {
  Wire.beginTransmission(adresse);
  Wire.write(0x01);
  if (Wire.endTransmission() != 0) return false;

  Wire.beginTransmission(adresse);
  Wire.write(0x10);
  return Wire.endTransmission() == 0;
}


float lireBH1750() {
  if (!bhAddr) return NAN;

  if (Wire.requestFrom((uint8_t)bhAddr, (uint8_t)2) != 2) {
    while (Wire.available()) Wire.read();
    return NAN;
  }

  const uint16_t haut = static_cast<uint16_t>(Wire.read());
  const uint16_t bas = static_cast<uint16_t>(Wire.read());
  return ((haut << 8) | bas) / 1.2f;
}


void lireCapteurs(uint32_t now) {
  if (now - tCapteurs >= 2000) {
    tCapteurs = now;

    if (bmeOk) {
      float t = bme.readTemperature();
      float h = bme.readHumidity();
      float p = bme.readPressure() / 100.0f;

      bmeValide = isfinite(t) && isfinite(h) && isfinite(p) &&
                  t >= -40 && t <= 85 &&
                  h >= 0 && h <= 100 && p > 0;

      if (bmeValide) {
        temp = t;
        hum = h;
        pres = p;
        dernierBme = millis();

        if (ccsOk && t >= -25 && t <= 50) {
          ccs.setEnvironmentalData(hum, temp);
        }
      }
    }

    lux = lireBH1750();
  }

  if (now - tCcs >= 1000) {
    tCcs = now;

    if (ccsOk && ccs.available()) {
      if (ccs.readData()) {
        ccsValide = false;
      } else {
        co2 = ccs.geteCO2();
        tvoc = ccs.getTVOC();
        ccsValide = co2 >= 400 && co2 <= 10000 &&
                    tvoc >= 0 && tvoc <= 5000;

        if (ccsValide) dernierCcs = millis();
      }
    }
  }
}


bool bmeFrais(uint32_t now) {
  return bmeValide && now - dernierBme < PERIME;
}

bool ccsFrais(uint32_t now) {
  return ccsValide && now - dernierCcs < PERIME;
}


const char* const NIVEAUX[] = {"bon", "moyen", "mauvais"};

int niveauAir(uint32_t now) {
  if (!bmeFrais(now) || !ccsFrais(now)) return -1;

  int qCo2 = co2 < 800 ? 0 : (co2 <= 1200 ? 1 : 2);
  int qVoc = tvoc < 220 ? 0 : (tvoc <= 660 ? 1 : 2);
  int qHum = (hum >= 40 && hum <= 60) ? 0 :
             ((hum >= 30 && hum <= 70) ? 1 : 2);
  int qTemp = (temp >= 18 && temp <= 24) ? 0 :
              ((temp >= 16 && temp <= 27) ? 1 : 2);

  return max(max(qCo2, qVoc), max(qHum, qTemp));
}


/********************** Ventilateur *******************************/

void reglerVentilo(bool marche) {
  if (!fanOk || marche == ventiloOn) return;

  if (!ledcWrite(PIN_FAN, marche ? 255 : 0)) {
    Serial.println("[Ventilo] Echec de commande PWM.");
    return;
  }

  ventiloOn = marche;
  etatAEnvoyer = true;
  Serial.printf("[Ventilo] %s | mode %s\n",
                ventiloOn ? "on" : "off",
                modeAuto ? "auto" : "manuel");
}


void majVentilo(uint32_t now) {
  int niveau = niveauAir(now);

  if (niveau != qualitePrecedente) {
    qualitePrecedente = niveau;
    etatAEnvoyer = true;

    Serial.printf(
      "[Ventilo] Niveau air = %d | CO2=%d ppm | TVOC=%d ppb | T=%.1f C | H=%.1f %%\n",
      niveau, co2, tvoc, temp, hum
    );
  }

  if (!modeAuto) return;

  // ON uniquement si la qualité est mauvaise.
  // OFF dès que la qualité est bonne, moyenne ou inconnue.
  if (niveau == 2) {
    reglerVentilo(true);
  } else {
    reglerVentilo(false);
  }
}


/********************** PIR *******************************/

void lirePir(uint32_t now) {
  if (!pirPret) {
    if (now - debutPir < PIR_CHAUFFE) return;
    pirPret = true;
    etatAEnvoyer = true;
  }

  bool haut = digitalRead(PIN_PIR) == HIGH;
  bool ancienOccupee = occupee;

  if (haut) {
    dernierMouvement = now;
    occupee = true;

    if (!pirHaut && clientANDRE.connected()) {
      mouvementAPublier = true;
    }
  } else if (occupee && now - dernierMouvement >= PIR_OCCUPATION) {
    occupee = false;
  }

  pirHaut = haut;
  if (occupee != ancienOccupee) etatAEnvoyer = true;
}


/******************* Bandeau LED *******************************/


bool recevoirEffetLed(const JsonDocument& doc) {
  const char* effet = doc["effet"] | "";
  const char* couleur = doc["couleur"] | "";
  const bool chenillard = strcmp(effet, "chenillard") == 0;

  if (!chenillard && strcmp(effet, "pulsation") != 0) return false;
  if (strlen(couleur) != 7 || couleur[0] != '#') return false;
  if (!doc["duree_ms"].is<int>()) return false;

  const int duree = doc["duree_ms"].as<int>();
  if (duree < 200 || duree > 15000) return false;

  uint32_t rgb = 0;
  for (int i = 1; i <= 6; ++i) {
    const char c = couleur[i];
    int chiffre;

    if (c >= '0' && c <= '9') chiffre = c - '0';
    else if (c >= 'a' && c <= 'f') chiffre = c - 'a' + 10;
    else if (c >= 'A' && c <= 'F') chiffre = c - 'A' + 10;
    else return false;

    rgb = (rgb << 4) | chiffre;
  }

  if (!ledsActives) {
    Serial.println("[LED] Animation ignoree : bandeau eteint.");
    return true;
  }

  effetLedR = (rgb >> 16) & 255;
  effetLedG = (rgb >> 8) & 255;
  effetLedB = rgb & 255;
  effetLedChenillard = chenillard;
  dureeEffetLed = static_cast<uint32_t>(duree);
  debutEffetLed = millis();
  effetLedActif = true;

  Serial.printf("[LED] %s | %s | %lu ms\n",
                effet, couleur, (unsigned long)dureeEffetLed);
  return true;
}


/********************************** Bouton Buzzer  ************************/

void lireBoutonBuzzer(uint32_t now) {
  const bool lecture = digitalRead(PIN_BOUTON_BUZZER);

  if (lecture != boutonPrec) {
    changementBouton = now;
    boutonPrec = lecture;
  }

  if ((now - changementBouton) >= ANTI_REBOND_BOUTON &&
      lecture != boutonStable) {
    boutonStable = lecture;

    // INPUT_PULLUP : LOW = bouton appuyé.
    if (boutonStable == LOW) {
      silence = !silence;
      debutSilence = now;
      etatAEnvoyer = true;

      if (silence) {
        if (sonAutomatique) arreterSon();
        Serial.println("[Bouton] Sons automatiques coupes.");
      } else {
        Serial.println("[Bouton] Sons automatiques reactives.");
      }
    }
  }
}


/******************* CALLBACK MQTT **********************/

void callback(char* topic, byte* message, unsigned int length) {
  // Commande simple on/off du bandeau.
  if (strcmp(topic, TOPIC_LED_TD) == 0) {
    if (length > 12) return;

    char commande[13];
    memcpy(commande, message, length);
    commande[length] = '\0';

    String texte(commande);
    texte.trim();

    if (texte == "on" || texte == "off") {
      ledsActives = texte == "on";

      if (!ledsActives) {
        effetLedActif = false;
        strip.clear();
        strip.show();
      }

      etatAEnvoyer = true;
      Serial.printf("[MQTT] Bandeau : %s\n",
                    ledsActives ? "on" : "off");
    }
    return;
  }

  JSON_DOC(doc);
  if (deserializeJson(doc, message, length) || !doc.is<JsonObject>()) {
    Serial.println("[MQTT] Commande JSON invalide, ignoree.");
    return;
  }

  // Animation LED temporaire.
  if (strcmp(topic, TOPIC_LED) == 0) {
    if (!recevoirEffetLed(doc)) {
      Serial.println("[LED] Commande invalide : effet/couleur/duree_ms.");
    }
    return;
  }

  // Message pour l'écran OLED.
  if (strcmp(topic, TOPIC_MESSAGE) == 0) {
    snprintf(ligne1, sizeof(ligne1), "%s", doc["ligne1"] | "");
    snprintf(ligne2, sizeof(ligne2), "%s", doc["ligne2"] | "");
    messageActif = ligne1[0] || ligne2[0];
    debutMessage = millis();
    return;
  }

  // Commandes ventilateur et silence.
  if (strcmp(topic, TOPIC_CMD) == 0) {
    const char* mode = doc["mode"] | "";

    if (strcmp(mode, "auto") == 0) modeAuto = true;
    else if (strcmp(mode, "manuel") == 0) modeAuto = false;

    const char* ventilo = doc["ventilo"] | "";
    if (!modeAuto) {
      if (strcmp(ventilo, "on") == 0) reglerVentilo(true);
      else if (strcmp(ventilo, "off") == 0) reglerVentilo(false);
    }

    if (doc["silence"].is<bool>()) {
      silence = doc["silence"].as<bool>();
      debutSilence = millis();

      if (silence && sonAutomatique) {
        arreterSon();
      }
    }

    majVentilo(millis());
    etatAEnvoyer = true;
    return;
  }

  // Commande buzzer.
  if (strcmp(topic, TOPIC_BUZZER) == 0) {
    const char* code = doc["code"] | "";

    if (strcmp(code, "STOP") == 0 || strcmp(code, "AUCUN") == 0) {
      alarmeRougeActive = false;
      arreterSon();
      Serial.println("[Buzzer] Arret demande par MQTT.");
      return;
    }

    const char* source = doc["source"] | "manuel";
    const bool automatique = strcmp(source, "manuel") != 0;
    const bool estAlarme = strcmp(code, "ALARME") == 0 ||
                           strcmp(source, "alerte") == 0;

    if (!buzzerOk) return;

    // On mémorise d'abord l'alarme, même si le silence est actif.
    // Elle pourra reprendre automatiquement après la fin du silence.
    if (estAlarme) {
      bool valide = false;

      if (strcmp(code, "TOCCATA") == 0) {
        Note temporaire[MAX_NOTES];
        size_t nombre = 0;
        const char* sequence = doc["notes"] | "";
        valide = chargerNotesDans(sequence, temporaire, nombre);
        if (valide) {
          memcpy(notesAlarme, temporaire, nombre * sizeof(Note));
          nbNotesAlarme = nombre;
        }
      } else {
        valide = chargerNotesDans(doc["notes"] | "", notesAlarme, nbNotesAlarme);
      }

      if (!valide) {
        Serial.println("[Buzzer] Sequence d'alarme invalide.");
        return;
      }

      alarmeRougeActive = true;
      Serial.println("[Buzzer] Alarme rouge active : répétition autorisée.");
    }

    // Le silence bloque uniquement les sons automatiques.
    if (silence && automatique) {
      Serial.println("[Buzzer] Son automatique ignore : silence actif.");
      return;
    }

    if (strcmp(code, "TOCCATA") == 0) {
      chargerToccata();
      demarrerSequence(notes, nbNotes, automatique, millis());
    } else {
      if (!chargerNotes(doc["notes"] | "")) {
        Serial.println("[Buzzer] Sequence de notes invalide ou trop longue.");
        return;
      }
      demarrerSequence(notes, nbNotes, automatique, millis());
    }

    Serial.printf("[Buzzer] %s (%u notes)\n",
                  code, (unsigned)nbNotes);
  }
}


/************************** Ecran OLED *****************************/

const char* textePir() {
  if (!pirPret) return "Stabilisation";
  return pirHaut ? "Mouvement" : "Aucun mouvement";
}

void afficher(uint32_t now) {
  if (!oledOk || now - tOled < 250) return;
  tOled = now;

  if (now - tPage >= PERIODE_PAGE) {
    tPage = now;
    pageGaz = !pageGaz;
  }

  if (messageActif && now - debutMessage >= 12000) {
    messageActif = false;
  }

  oled.clearDisplay();
  oled.setCursor(0, 0);
  oled.print(WiFi.status() == WL_CONNECTED ? "WiFi OK" : "WiFi --");
  oled.println(clientANDRE.connected() ? " | MQTT OK" : " | MQTT --");
  oled.print("PIR: ");
  oled.println(textePir());
  oled.println();

  if (messageActif) {
    oled.println(ligne1);
    oled.println(ligne2);
  } else if (!pageGaz) {
    if (bmeFrais(now)) {
      oled.print("Temp: ");
      oled.print(temp, 1);
      oled.println(" C");
      oled.print("Hum:  ");
      oled.print(hum, 1);
      oled.println(" %");
      oled.print("Pres: ");
      oled.print(pres, 1);
      oled.println(" hPa");
    } else {
      oled.println("BME280: indisponible");
    }
  } else {
    if (ccsFrais(now)) {
      oled.print("eCO2: ");
      oled.print(co2);
      oled.println(" ppm");
      oled.print("TVOC: ");
      oled.print(tvoc);
      oled.println(" ppb");
    } else {
      oled.println("CCS811: attente");
    }

    if (isfinite(lux)) {
      oled.print("Lux:  ");
      oled.print(lux, 1);
      oled.println(" lx");
    } else {
      oled.println("BH1750: indisponible");
    }
  }

  oled.display();
}

/*************************** Moniteur Série *********************************/

void afficherSerie(uint32_t now) {
  if (now - tSerie < 2000) return;
  tSerie = now;

  if (bmeFrais(now)) {
    Serial.printf("[BME280] T=%.1f C | HR=%.1f %% | P=%.1f hPa\n",
                  temp, hum, pres);
  } else {
    Serial.println(bmeOk
      ? "[BME280] Attente de donnees valides"
      : "[BME280] Non detecte (0x76/0x77)");
  }

  if (ccsFrais(now)) {
    Serial.printf("[CCS811] eCO2=%d ppm (estime) | TVOC=%d ppb\n",
                  co2, tvoc);
  } else {
    Serial.println(ccsOk
      ? "[CCS811] Attente de donnees valides"
      : "[CCS811] Non detecte (0x5A)");
  }

  if (isfinite(lux)) {
    Serial.printf("[BH1750] %.1f lx\n", lux);
  } else {
    Serial.println(bhAddr
      ? "[BH1750] Lecture indisponible"
      : "[BH1750] Non detecte (0x23/0x5C)");
  }

  Serial.printf("[PIR] %s\n", textePir());
}


/********************** MQTT et Réseau *********************************/


void reconnect(uint32_t now) {
  if (essaiMqttFait && now - tEssai < 5000) return;

  essaiMqttFait = true;
  Serial.printf("[MQTT] Connexion a %s:%u ...\n",
                mqtt_server, (unsigned)MQTT_PORT);

  bool ok = MQTT_USER[0]
              ? clientANDRE.connect(mqttId, MQTT_USER, MQTT_PASS)
              : clientANDRE.connect(mqttId);

  tEssai = millis();

  if (!ok) {
    Serial.printf("[MQTT] Echec : state=%d\n", clientANDRE.state());
    return;
  }

  if (!clientANDRE.subscribe(TOPIC_LED_TD) ||
      !clientANDRE.subscribe(TOPIC_LED) ||
      !clientANDRE.subscribe(TOPIC_MESSAGE) ||
      !clientANDRE.subscribe(TOPIC_CMD) ||
      !clientANDRE.subscribe(TOPIC_BUZZER)) {
    Serial.println("[MQTT] Impossible d'envoyer les abonnements.");
    clientANDRE.disconnect();
    return;
  }

  Serial.printf("[MQTT] Connecte : %s\n", mqttId);
  premiereMesure = true;
  etatAEnvoyer = true;
}



void gererReseau(uint32_t now) {
  bool wifi = WiFi.status() == WL_CONNECTED;

  if (wifi != wifiAvant) {
    wifiAvant = wifi;

    if (wifi) {
      Serial.print("[Wi-Fi] IP : ");
      Serial.println(WiFi.localIP());
      essaiMqttFait = false;
    } else {
      espClientANDRE.stop();
      mouvementAPublier = false;
      Serial.println("[Wi-Fi] Deconnecte ; affichage local actif.");
    }
  }

  if (!wifi) return;

  if (clientANDRE.connected()) clientANDRE.loop();
  else if (!sonActif) reconnect(now);
}

void setup_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  Serial.printf("[Wi-Fi] Connexion a %s...\n", ssid);
  WiFi.begin(ssid, password);
}

bool publierMesures() {
  JSON_DOC(doc);

  doc["co2"] = co2;
  doc["tvoc"] = tvoc;
  doc["temp"] = temp;
  doc["hum"] = hum;

  if (pres >= 300 && pres <= 1100) doc["pres"] = pres;
  if (isfinite(lux)) doc["lux"] = lux;
  if (pirPret) doc["presence"] = occupee;

  char json[256];
  if (measureJson(doc) >= sizeof(json)) return false;
  serializeJson(doc, json, sizeof(json));

  bool ok = clientANDRE.publish(TOPIC_MESURES, json);
  if (ok) Serial.printf("[MQTT] Mesures : %s\n", json);
  return ok;
}



bool publierEtat(uint32_t now) {
  JSON_DOC(doc);

  int niveau = niveauAir(now);
  if (niveau >= 0) doc["qualite"] = NIVEAUX[niveau];
  else doc["qualite"] = nullptr;

  doc["ventilo"] = ventiloOn ? "on" : "off";
  doc["mode"] = modeAuto ? "auto" : "manuel";
  doc["wifi"] = "ok";
  doc["led"] = ledsActives ? "on" : "off";
  if (pirPret) doc["presence"] = occupee;

  char json[192];
  if (measureJson(doc) >= sizeof(json)) return false;
  serializeJson(doc, json, sizeof(json));

  bool ok = clientANDRE.publish(TOPIC_ETAT, json);
  if (ok) Serial.printf("[MQTT] Etat : %s\n", json);
  return ok;
}



void publierMqtt(uint32_t now) {
  if (!clientANDRE.connected()) {
    mouvementAPublier = false;
    return;
  }

  if (mouvementAPublier) {
    mouvementAPublier = false;

    if (!clientANDRE.publish(
          TOPIC_PRESENCE,
          "{\"mouvement\":true,\"source\":\"pir\"}")) {
      Serial.println("[MQTT] Publication PIR echouee.");
    }
  }

  if (premiereMesure || now - tMesures >= PERIODE_MQTT) {
    bool bFrais = bmeFrais(now);
    bool cFrais = ccsFrais(now);

    if (bFrais && cFrais) {
      premiereMesure = false;
      tMesures = now;

      if (!publierMesures()) {
        Serial.println("[MQTT] Publication mesures echouee.");
      }
    } else if (now - tDiagnostic >= 10000) {
      tDiagnostic = now;
      Serial.printf("[MQTT] Mesures en attente : BME280=%s, CCS811=%s\n",
                    bFrais ? "OK" : "indisponible",
                    cFrais ? "OK" : "indisponible");
    }
  }

  if (etatAEnvoyer || now - tEtat >= PERIODE_MQTT) {
    etatAEnvoyer = false;
    tEtat = now;

    if (!publierEtat(now)) {
      Serial.println("[MQTT] Publication etat echouee.");
    }
  }
}

/****************************** Bandeau LED *************************************/



void danser(uint32_t now) {
  if (!ledsActives || now - tLed < 40) return;
  tLed = now;

  strip.setBrightness(isfinite(lux) && lux < 10 ? 16 : 50);
  strip.clear();

  const uint32_t age = now - debutEffetLed;
  if (effetLedActif && age >= dureeEffetLed) {
    effetLedActif = false;
  }

  if (effetLedActif) {
    if (effetLedChenillard) {
      const int pas = (age / 100) % (2 * (NB_LED - 1));
      const int tete = pas < NB_LED
                         ? pas
                         : 2 * (NB_LED - 1) - pas;

      for (int i = 0; i < NB_LED; ++i) {
        const int distance = abs(i - tete);
        const uint16_t intensite = distance == 0 ? 255 :
                                   distance == 1 ? 80 :
                                   distance == 2 ? 20 : 0;

        strip.setPixelColor(
          i,
          strip.Color(
            (uint16_t)effetLedR * intensite / 255,
            (uint16_t)effetLedG * intensite / 255,
            (uint16_t)effetLedB * intensite / 255));
      }
    } else {
      const uint16_t phase = age % 1600;
      const uint16_t rampe = phase < 800 ? phase : 1600 - phase;
      const uint16_t intensite = 25 + rampe * 230UL / 800;

      const uint32_t couleur = strip.Color(
        (uint16_t)effetLedR * intensite / 255,
        (uint16_t)effetLedG * intensite / 255,
        (uint16_t)effetLedB * intensite / 255);

      for (int i = 0; i < NB_LED; ++i) {
        strip.setPixelColor(i, couleur);
      }
    }
  } else {
    const int niveau = niveauAir(now);
    uint32_t couleur = 0;

    if (niveau == 0) {
      couleur = strip.Color(0, 60, 0);
    } else if (niveau == 1) {
      couleur = strip.Color(100, 35, 0);
    } else if (niveau == 2) {
      const uint16_t phase = now % 2000;
      const uint16_t rampe = phase < 1000 ? phase : 2000 - phase;
      const uint8_t rouge = 30 + rampe * 225UL / 1000;
      couleur = strip.Color(rouge, 0, 0);
    }

    if (niveau >= 0) {
      for (int i = 0; i < NB_LED; ++i) {
        strip.setPixelColor(i, couleur);
      }
    } else {
      strip.setPixelColor(
        (now / 180) % NB_LED,
        strip.Color(65, 0, 90));
    }
  }

  strip.show();
}



/******************************** Setup et Loop *********************************/


void setup() {
  Serial.begin(115200);

  pinMode(PIN_FAN, OUTPUT);
  digitalWrite(PIN_FAN, LOW);

  buzzerOk = ledcAttachChannel(PIN_BUZZER, 2000, 10, CANAL_BUZZER);
  fanOk = ledcAttachChannel(PIN_FAN, 5000, 8, CANAL_FAN);

  arreterSon();
  if (fanOk) ledcWrite(PIN_FAN, 0);

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_BOUTON_BUZZER, INPUT_PULLUP);

  // Initialisation explicite pour éviter un faux appui au démarrage.
  boutonPrec = digitalRead(PIN_BOUTON_BUZZER);
  boutonStable = boutonPrec;
  changementBouton = millis();

  debutPir = millis();

  strip.begin();
  strip.clear();
  strip.show();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  oledOk = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C, false, false);
  if (oledOk) {
    oled.clearDisplay();
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextWrap(false);
    oled.display();
  }

  bmeOk = bme.begin(0x76, &Wire) || bme.begin(0x77, &Wire);
  ccsOk = ccs.begin(0x5A, &Wire);
  if (ccsOk) ccs.setDriveMode(CCS811_DRIVE_MODE_1SEC);

  if (initBH1750(0x23)) bhAddr = 0x23;
  else if (initBH1750(0x5C)) bhAddr = 0x5C;

  Serial.printf(
    "[Init] OLED=%d BME280=%d CCS811=%d BH1750=0x%02X "
    "BuzzerPWM=%d FanPWM=%d BoutonGPIO=%d\n",
    oledOk, bmeOk, ccsOk, (unsigned)bhAddr,
    buzzerOk, fanOk, PIN_BOUTON_BUZZER);

  uint64_t mac = ESP.getEfuseMac();
  snprintf(mqttId, sizeof(mqttId),
           "espClientANDRE-%012llX",
           (unsigned long long)mac);

  clientANDRE.setServer(mqtt_server, MQTT_PORT);
  clientANDRE.setCallback(callback);
  clientANDRE.setSocketTimeout(2);

  if (!clientANDRE.setBufferSize(768)) {
    Serial.println("[MQTT] Allocation du tampon impossible.");
  }

  setup_wifi();
}


void loop() {
  uint32_t now = millis();

  majBuzzer(now);
  lireBoutonBuzzer(now);
  lirePir(now);
  lireCapteurs(now);

  now = millis();

  majBuzzer(now);
  majVentilo(now);
  danser(now);
  afficher(now);
  afficherSerie(now);
  gererReseau(millis());
  publierMqtt(millis());
}
