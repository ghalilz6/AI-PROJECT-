import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import lejos.hardware.Button;
import lejos.hardware.lcd.LCD;
import lejos.robotics.Color;
import lejos.robotics.SampleProvider;
import lejos.robotics.localization.OdometryPoseProvider;
import lejos.robotics.navigation.Pose;
import lejos.utility.Delay;

// La classe Fonctionnalite : les actions de jeu du robot, utilisées par Match (le programme
// de compétition) et par TestET (les tests).
//
// Organisation du fichier :
// 1. Stratégie de match : premier palet, puis cycles « chercher, saisir, marquer »
// 2. Recherche et saisie d'un palet
// 3. Retour au but et recalage sur le terrain
// 4. Homologation
// 5. Tournoi 1v1 et défense
// 6. Balayage ultrason et analyse du profil
// 7. Diagnostics
// 8. Outils internes
//
// Le robot suit sa vraie orientation avec les compte-tours des roues (odométrie) : quand il tient
// un palet, il se tourne face au but avec cette orientation, sans balayer le mur, et va déposer.
//
// Convention : cap 0 = face au but adverse, angle positif = vers la gauche.
// On part du principe que les pinces sont fermées au démarrage.
public class Fonctionnalite {

	// =====================================================================
	// CONSTANTES (réglages)
	// =====================================================================

	// --- Vitesses ---
	static final double VITESSE_LIN_DEFAUT = 30;     // cm/s
	static final double VITESSE_ROT_DEFAUT = 90;     // degrés/s
	static final double VITESSE_ROT_BALAYAGE = 45;   // degrés/s : lent pour avoir une mesure par degré environ
	static final double VITESSE_APPROCHE_PALET = 25; // cm/s : le tactile est lu toutes les 10 ms (2,5 mm à cette vitesse)

	// --- Pinces et saisie ---
	static final int OUVERTURE_PINCES_PALET = 800;   // degrés moteur (900 trop ouvert, 600 pas assez : le palet bloquait avant le tactile)
	// Ouverture des pinces (degrés moteur) pour saisir un palet après une recherche.
	static final int OUVERTURE_PINCES_SAISIE = 800;
	// Distance ajoutée à la distance mesurée du palet pour être sûr de l'atteindre.
	static final double MARGE_APPROCHE_PALET_CM = 15; // 25 faisait avancer ~1 s de trop quand le tactile ne s'activait pas
	// Si true, un palet n'est compté que si le capteur tactile a été appuyé. Mettre false si le tactile ne touche pas le palet.
	static final boolean VERIFIER_PALET_AVEC_TOUCHER = true;
	// Nombre maximum de tentatives dans les boucles de ramassage (évite de tourner en rond).
	static final int ESSAIS_MAX = 5;

	// --- Terrain ---
	// Couleur de la ligne qui limite l'en-but.
	static final int COULEUR_LIGNE_BUT = Color.WHITE;
	// Nombre de lectures identiques d'affilée pour valider une couleur (évite les erreurs au bord des lignes).
	static final int LECTURES_COULEUR_STABLES = 2;
	// Distance parcourue après la ligne blanche avant de lâcher le palet (l'en-but fait 30 cm).
	static final double AVANCE_DANS_EN_BUT_CM = 0; // 0 : on s'arrête sur la ligne blanche, les roues ne la dépassent pas
	// Distance parcourue au départ pour sortir de notre propre en-but (sinon on s'arrêterait sur notre ligne blanche).
	static final double DEPART_HORS_EN_BUT_CM = 40;
	// Distance (cm) entre le mur de côté et la ligne noire du milieu.
	static final double DISTANCE_MUR_CM = 100;
	// Distance maximale (cm) d'une mesure prise en compte pour repérer un mur.
	static final double PORTEE_MAX_MUR_CM = 200;

	// --- Premier palet ---
	// Premier palet : distance du palet au départ (code en dur).
	static final double DISTANCE_PREMIER_PALET_CM = 60;
	// Premier palet : on commence à refermer les pinces à cette distance avant la fin des 60 cm.
	static final double FERMETURE_AVANT_PALET_CM = 12;
	// Premier palet : vitesses plus rapides (les autres tests gardent les vitesses par défaut).
	static final double VITESSE_LIN_PREMIER = 35;  // cm/s (40 : trop vite, poussait les palets)
	static final double VITESSE_ROT_PREMIER = 200; // degrés/s
	static final int VITESSE_PINCES_PREMIER = 1000; // deg/s (1400 : le moteur décrochait, pinces pas ouvertes)
	// Premier palet : écart en diagonale après la prise (tourner, avancer, se remettre droit).
	// Vers la DROITE (négatif) : on se met dans le couloir entre la colonne de départ et celle du centre
	// (colonnes à 50 cm). Décalage = 50 x sin 30° = 25 cm (milieu du couloir) ; avancée vers le but = 43 cm.
	static final double ANGLE_DIAGONALE_DEG = -30; // négatif = vers la droite (avant : +30, à gauche)
	static final double LONGUEUR_DIAGONALE_CM = 50; // 25 cm de décalage = milieu du couloir entre 2 colonnes

	// --- Détection et visée des palets (ultrason) : le palet est l'objet le plus proche ---
	// Distance minimale (cm) d'un objet pour être pris pour un palet.
	static final double PORTEE_MIN_PALET_CM = 15;
	// Distance maximale (cm) d'un objet pour être pris pour un palet.
	static final double PORTEE_MAX_PALET_CM = 100;
	// Mesures à moins de (distance min + cette tolérance) considérées comme le même objet, pour viser son centre.
	static final float TOLERANCE_OBJET_CM = 5;
	// Nombre de degrés sans mesure tolérés à l'intérieur d'un objet.
	static final int TROUS_MAX_DEG = 3;
	// Un objet plus large que ça (en degrés, vu pendant le 360) est un mur, pas un palet.
	// 45 rejetait les vrais palets (le faisceau de l'ultrason est large) -> 75. Un mur proche fait bien plus.
	static final int LARGEUR_MAX_PALET_DEG = 75;
	// Zone où chercher les palets, en cap : 180 = dos au but adverse (vers notre camp).
	// Tout ce qui est vu hors de cette zone (mur du but adverse, murs de côté) est ignoré.
	static final double CAP_ZONE_PALETS_DEG = 180;
	// Demi-largeur de la zone (degrés) : 45 -> on cherche de 135° à 225° de cap (55 voyait parfois le mur de côté).
	static final double DEMI_ZONE_PALETS_DEG = 45;
	// Demi-angle (degrés) du petit balayage de visée fine fait face au palet avant d'avancer.
	static final int DEMI_BALAYAGE_FIN_DEG = 40;
	// Pendant la visée fine, on ne garde que les mesures à ± cette distance de celle du palet trouvé au 360.
	static final float TOLERANCE_VISEE_FIN_CM = 20;
	// Correction de la rotation vers le palet (1.0 = aucune). Tourne trop -> diminuer ; pas assez -> augmenter.
	static final double FACTEUR_VISEE = 1.0;
	// Correction finale de la visée (degrés, positif = vers la gauche), ajoutée juste avant d'avancer.
	// 0 par défaut (le décalage vu avant venait des pinces qui ne s'ouvraient pas).
	// Si le palet passe à gauche de la pince : mettre 2 ou 3 ; à droite : -2 ou -3.
	static final double CORRECTION_VISEE_DEG = -2; // 0 : palet un peu à droite de la pince ; -4 : un peu à gauche -> -2
	// Retard de l'ultrason (s) : pendant le balayage, l'objet est vu un peu "après" sa vraie direction.
	static final double RETARD_ULTRASON_S = 0.04;

	// --- Regard derrière (après un but) ---
	// Demi-angle du balayage "regard derrière" autour du cap 180 (90 : de 90° à 270°).
	static final int DEMI_REGARD_DERRIERE_DEG = 90;
	// Visée fine après un regard derrière : ±25° suffit (le balayage est déjà précis), au lieu de ±40°.
	static final int DEMI_VISEE_DERRIERE_DEG = 25;

	// --- Recalage face au mur ---
	// Demi-angle (degrés) du balayage pour s'aligner face au mur du but adverse.
	static final int DEMI_ALIGNEMENT_MUR_DEG = 30;
	// Mesures du mur gardées : à moins de (distance minimale + cette tolérance), pour trouver la perpendiculaire.
	static final float TOLERANCE_MUR_CM = 4;

	// --- Homologation ---
	// Homologation centre : le robot partait ~5° à gauche du palet -> 5° de plus vers la droite (négatif = droite).
	static final double CORRECTION_VISEE_HOMOLOGATION_DEG = -3; // un petit peu à droite (négatif = droite)
	// Pour l'homologation : distance parcourue avant de chercher le palet du centre.
	static final double APPROCHE_CENTRE_CM = 60;

	// --- Tournoi 1v1 (toucher le robot adverse = éliminé) ---
	// Tournoi : objet plus large que ça = robot adverse (de travers ~80-90°) ; un palet fait ~40-50°.
	static final int LARGEUR_MAX_PALET_TOURNOI_DEG = 65;
	// Tournoi : si la distance de la cible change de plus que ça en 0,5 s (robot immobile), elle bouge = robot.
	static final float TOLERANCE_IMMOBILE_CM = 4;
	// Tournoi : pendant l'approche, si l'objet est plus proche que prévu de plus que ça, il vient vers nous.
	static final float SEUIL_OBJET_QUI_APPROCHE_CM = 10;
	// Tournoi : distance de recul quand un robot est détecté pendant l'approche.
	static final double RECUL_ROBOT_CM = 20;

	// =====================================================================
	// ATTRIBUTS ET CONSTRUCTEURS
	// =====================================================================
	// Correction de visée ajoutée seulement pendant certains tests (0 = aucune, le 360 + but validé n'est pas changé).
	double correctionViseeEnPlus = 0;
	// false seulement pendant l'homologation centre : on va déposer même si le capteur tactile n'a pas été appuyé.
	boolean verifierToucher = true;
	// Tournoi : true si la dernière recherche a été abandonnée parce que la cible était un robot.
	boolean robotDetecte = false;
	// Match : true si le dernier regard derrière a trouvé un palet (même s'il a été raté ensuite).
	boolean paletVuDerriere = false;
	final Moteur moteur;
	final Capteur capteur;
	// Orientation réelle du robot, calculée avec les roues (0 = face au but adverse, positif = gauche).
	final OdometryPoseProvider odometrie;
	int nbPalets = 0;
	// Heure de début du match (ms) et temps du premier palet marqué (ms depuis le début, -1 si aucun).
	long debutMatchMs = System.currentTimeMillis();
	long tempsPremierPaletMs = -1;

	public Fonctionnalite() {
		moteur = new Moteur();
		odometrie = new OdometryPoseProvider(moteur.getPilot()); // départ : cap 0
		capteur = new Capteur();
		moteur.setVitesseLineaire(VITESSE_LIN_DEFAUT);
	}

	// Démarrage rapide (match lancé à distance) : le robot peut partir tout de suite,
	// la couleur et l'ultrason se créent pendant qu'il roule vers le premier palet.
	public Fonctionnalite(boolean demarrageRapide) {
		moteur = new Moteur();
		odometrie = new OdometryPoseProvider(moteur.getPilot()); // départ : cap 0
		capteur = new Capteur(demarrageRapide);
		moteur.setVitesseLineaire(VITESSE_LIN_DEFAUT);
	}

	// =====================================================================
	// 1. STRATÉGIE DE MATCH
	// Match enchaîne : marquerPremierPalet, puis après chaque but chercherDerriereEtMarquerPalet
	// (le robot est sur la ligne blanche adverse : au lieu d'un 360 il ne balaye que derrière lui,
	// dans la zone des palets, cap 180 ± DEMI_ZONE_PALETS_DEG), sinon chercherEtMarquerPalet (360).
	// =====================================================================
	// Remet le chrono et le compteur de palets à zéro (début de manche).
	public void demarrerChrono() {
		debutMatchMs = System.currentTimeMillis();
		tempsPremierPaletMs = -1;
		nbPalets = 0;
	}

	// Gère le premier palet (devant le robot au départ) : le prend et va le marquer.
	public void marquerPremierPalet() {
		SampleProvider toucher = capteur.getTouche().getTouchMode();
		float[] echantillon = new float[toucher.sampleSize()];
		boolean touche = false;

		// vitesses plus élevées pour ce test seulement (mêmes distances et angles = même trajectoire)
		moteur.setVitesseLineaire(VITESSE_LIN_PREMIER);
		moteur.setVitesseRotation(VITESSE_ROT_PREMIER);
		moteur.setVitessePinces(VITESSE_PINCES_PREMIER);

		moteur.debutMesureRotation(); // pour mesurer la distance parcourue sur les roues
		moteur.avancerAsync(DISTANCE_PREMIER_PALET_CM);
		moteur.ouvrirPinces(OUVERTURE_PINCES_PALET); // s'ouvre pendant que le robot avance
		boolean fermetureLancee = false;
		while (moteur.isMoving()) {
			toucher.fetchSample(echantillon, 0);
			if (echantillon[0] > 0.5f) {
				touche = true;
				moteur.stop();
				break;
			}
			// code en dur : le palet est à 60 cm, on commence à refermer un peu avant d'y être
			if (!fermetureLancee && moteur.distanceDepuisDebut() >= DISTANCE_PREMIER_PALET_CM - FERMETURE_AVANT_PALET_CM) {
				moteur.fermerPincesSansAttendre();
				fermetureLancee = true;
			}
			attendre(5);
		}
		moteur.stop();
		if (fermetureLancee) {
			moteur.attendrePinces();
		} else {
			moteur.fermerPinces();
		}
		// code en dur : on part du principe que le palet est pris (même si le capteur n'a pas été appuyé)

		// petite rotation à droite + diagonale : on passe dans le couloir entre les colonnes de palets
		moteur.tourner(ANGLE_DIAGONALE_DEG);
		moteur.avancer(LONGUEUR_DIAGONALE_CM);
		moteur.tourner(-ANGLE_DIAGONALE_DEG);

		deposerPaletSurLigneBut(VITESSE_LIN_PREMIER);
		paletMarque();

		// on remet les vitesses normales pour la suite
		moteur.setVitesseLineaire(VITESSE_LIN_DEFAUT);
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		moteur.vitessePincesParDefaut();
	}

	// Cherche le palet le plus proche (360), le saisit, se remet face au but adverse
	// (avec le cap mémorisé depuis le départ) et va le déposer derrière la ligne blanche.
	// Renvoie true si un palet a été marqué
	public boolean chercherEtMarquerPalet() {
		if (!chercherEtAttraperPalet()) {
			return false;
		}
		ramenerPaletAuBut();
		return true;
	}

	// Regard derrière + saisie, puis retour au but et dépôt.
	public boolean chercherDerriereEtMarquerPalet() {
		return chercherDerriereEtMarquerPalet(DEMI_REGARD_DERRIERE_DEG);
	}

	// Pareil avec un balayage de ± demiRegard autour du cap 180.
	public boolean chercherDerriereEtMarquerPalet(int demiRegard) {
		return chercherDerriereEtMarquerPalet(demiRegard, DEMI_VISEE_DERRIERE_DEG);
	}

	// Pareil en choisissant le demi-angle de la visée fine.
	public boolean chercherDerriereEtMarquerPalet(int demiRegard, int demiVisee) {
		if (!attraperPaletDerriere(demiRegard, demiVisee)) {
			return false;
		}
		ramenerPaletAuBut();
		return true;
	}

	// Tient un palet : se tourne face au but (orientation réelle, sans balayage), le dépose et le compte.
	public void ramenerPaletAuBut() {
		tournerFaceAuButSansScan(); // plus de balayage du mur : on sait où on est
		deposerPaletSurLigneBut();
		paletMarque();
	}

	// Compte un palet marqué et retient le temps du premier (bonus +3 et départage).
	private void paletMarque() {
		nbPalets++;
		if (tempsPremierPaletMs < 0) {
			tempsPremierPaletMs = System.currentTimeMillis() - debutMatchMs;
		}
	}

	// Marque les 3 premiers palets.
	public void marquerTroisPremiersPalets() {
		marquerPremierPalet();
		int essais = 0;
		while (nbPalets < 3 && essais < ESSAIS_MAX) {
			essais++;
			rejoindreLigneNoire();
			moteur.avancer(-10);
			if (viserEtAttraperPalet()) {
				reprendreCapInitial();
				deposerPaletSurLigneBut();
				paletMarque();
			}
		}
	}

	// Ramasse les 3 palets de la ligne centrale.
	public void marquerPaletsLigneCentrale() {
		int essais = 0;
		while (nbPalets < 6 && essais < ESSAIS_MAX) {
			essais++;
			rejoindreLigneNoire();
			moteur.avancer(45);
			if (viserEtAttraperPalet()) {
				reprendreCapInitial();
				deposerPaletSurLigneBut();
				paletMarque();
			}
		}
	}

	// =====================================================================
	// 2. RECHERCHE ET SAISIE D'UN PALET
	// =====================================================================
	// Fait un tour complet sur place, repère le palet le plus proche DANS LA ZONE DES PALETS
	// (dos au but adverse, cap 180 ± DEMI_ZONE_PALETS_DEG : les murs ne sont pas pris pour des palets),
	// se tourne vers lui, avance, le saisit et referme les pinces.
	// Renvoie true si un palet a été saisi
	public boolean chercherEtAttraperPalet() {
		// 1) tour complet, puis on ne garde que la zone des palets (dos au but adverse)
		double capDepart = moteur.getCap();
		float[] profilBrut = balayerProfil(360, true);
		float[] profil = profilBrut.clone();
		for (int a = 0; a < profil.length; a++) {
			double ecart = normaliserAngle(capDepart + a - CAP_ZONE_PALETS_DEG);
			if (Math.abs(ecart) > DEMI_ZONE_PALETS_DEG) {
				profil[a] = Float.POSITIVE_INFINITY; // mur adverse / murs de côté : ignorés
			}
		}
		float[] palet = trouverPaletSansMur(profilBrut, profil);
		if (palet == null) {
			// diagnostic : la plus petite distance vue dans la zone des palets
			float minZone = Float.POSITIVE_INFINITY;
			for (int a = 0; a < profilBrut.length; a++) {
				if (Math.abs(normaliserAngle(capDepart + a - CAP_ZONE_PALETS_DEG)) <= DEMI_ZONE_PALETS_DEG) {
					minZone = Math.min(minZone, profilBrut[a]);
				}
			}
			System.out.println("Aucun palet vu");
			System.out.println("Min zone: " + (Float.isInfinite(minZone) ? "rien" : (int) minZone + " cm"));
			return false;
		}
		double angle = normaliserAngle(palet[0]);
		double distance = palet[1];
		System.out.println("Palet: " + (int) angle + "deg " + (int) distance + "cm");

		// 2) se tourner vers lui
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		moteur.tourner(angle * FACTEUR_VISEE);

		// 3) visée fine dans les deux sens (annule le retard de l'ultrason)
		distance = viserFin(distance, DEMI_BALAYAGE_FIN_DEG);

		moteur.tourner(CORRECTION_VISEE_DEG + correctionViseeEnPlus);

		// 4) ouvrir les pinces, avancer tout droit et refermer sur le palet
		boolean tenu = saisirPalet(distance + MARGE_APPROCHE_PALET_CM);
		System.out.println(tenu ? "Palet saisi" : "Palet rate");
		return tenu;
	}

	// Regarde derrière (demi-tour de balayage, de 90° à 270°), vise et saisit le palet le plus proche.
	public boolean attraperPaletDerriere() {
		return attraperPaletDerriere(DEMI_REGARD_DERRIERE_DEG);
	}

	// Pareil avec un balayage de cap 180 - demiRegard à 180 + demiRegard.
	public boolean attraperPaletDerriere(int demiRegard) {
		return attraperPaletDerriere(demiRegard, DEMI_VISEE_DERRIERE_DEG);
	}

	// Pareil en choisissant aussi le demi-angle de la visée fine (±40 pour un palet plus loin).
	public boolean attraperPaletDerriere(int demiRegard, int demiVisee) {
		paletVuDerriere = false;
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		double capDebut = CAP_ZONE_PALETS_DEG - demiRegard;
		moteur.tourner(normaliserAngle(capDebut - moteur.getCap()));
		float[] profilBrut = balayerProfil(2 * demiRegard, true);
		float[] profil = profilBrut.clone();
		for (int a = 0; a < profil.length; a++) {
			if (Math.abs(a - demiRegard) > DEMI_ZONE_PALETS_DEG) {
				profil[a] = Float.POSITIVE_INFINITY;
			}
		}
		float[] palet = null;
		for (int essai = 0; essai < 10 && palet == null; essai++) {
			float[] candidat = trouverPlusProche(profil, false);
			if (candidat == null) {
				break;
			}
			int centre = Math.round(candidat[0]);
			int gauche = etendreObjet(profilBrut, centre, -1, candidat[1], false);
			int droite = etendreObjet(profilBrut, centre, +1, candidat[1], false);
			int largeur = droite - gauche + 1;
			System.out.println("Obj " + (int) (CAP_ZONE_PALETS_DEG - demiRegard + candidat[0]) + "d "
					+ (int) candidat[1] + "cm l" + largeur + (largeur <= LARGEUR_MAX_PALET_DEG ? " PALET" : " MUR"));
			if (largeur <= LARGEUR_MAX_PALET_DEG) {
				palet = candidat;
			} else {
				for (int i = Math.max(0, gauche); i <= Math.min(droite, profil.length - 1); i++) {
					profil[i] = Float.POSITIVE_INFINITY;
				}
			}
		}
		if (palet == null) {
			System.out.println("Rien derriere");
			return false;
		}
		paletVuDerriere = true;
		double capPalet = capDebut + palet[0];
		System.out.println("Palet: cap " + (int) normaliserAngle(capPalet) + " " + (int) palet[1] + "cm");
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		moteur.tourner(normaliserAngle(capPalet - moteur.getCap()) * FACTEUR_VISEE);
		double distance = viserFin(palet[1], demiVisee);
		moteur.tourner(CORRECTION_VISEE_DEG + correctionViseeEnPlus);
		boolean tenu = saisirPalet(distance + MARGE_APPROCHE_PALET_CM);
		System.out.println(tenu ? "Palet saisi" : "Palet rate");
		return tenu;
	}

	// Balaye 110 degrés devant lui, se place face au palet le plus proche, avance et l'attrape.
	// Renvoie true si un palet a été saisi
	public boolean viserEtAttraperPalet() {
		moteur.tourner(-55);
		moteur.setVitesseRotation(36);

		List<Float> distances = balayerDistances(110, true);
		int indice = indiceDistanceMinimale(distances, PORTEE_MIN_PALET_CM, PORTEE_MAX_PALET_CM);

		moteur.setVitesseRotation(90);
		if (indice < 0) {
			moteur.tourner(-55); // rien vu : on revient dans l'axe sans avancer à l'aveugle
			return false;
		}
		double distancePalet = distances.get(indice);
		moteur.tourner(-110 + indice * 110.000 / distances.size() + 10);
		return saisirPalet(distancePalet + MARGE_APPROCHE_PALET_CM);
	}

	// Ouvre les pinces, avance d'au plus distanceMaxCm et referme les pinces
	// dès que le capteur tactile est appuyé.
	// Renvoie true si un palet est tenu (tactile appuyé, ou toujours true si VERIFIER_PALET_AVEC_TOUCHER est false)
	public boolean saisirPalet(double distanceMaxCm) {
		SampleProvider toucher = capteur.getTouche().getTouchMode();
		float[] echantillon = new float[toucher.sampleSize()];
		boolean touche = false;

		// on ouvre TOUJOURS avant d'avancer (on part du principe que les pinces sont fermées ici),
		// même si l'état mémorisé dit "déjà ouvertes"
		moteur.setPincesOuvertes(false);
		moteur.ouvrirPinces(OUVERTURE_PINCES_SAISIE);
		System.out.println("Pinces: +" + moteur.getOuverturePinces() + " deg");
		moteur.setVitesseLineaire(VITESSE_APPROCHE_PALET);
		moteur.avancerAsync(distanceMaxCm);
		while (!Button.ENTER.isDown() && moteur.isMoving()) {
			toucher.fetchSample(echantillon, 0);
			if (echantillon[0] > 0.5f) {
				touche = true;
				break;
			}
			attendre(10);
		}
		moteur.stop();
		moteur.fermerPinces();
		moteur.setVitesseLineaire(VITESSE_LIN_DEFAUT);
		return touche || !VERIFIER_PALET_AVEC_TOUCHER || !verifierToucher;
	}

	// Avance pinces ouvertes (60 cm max) et les referme quand le capteur tactile est appuyé.
	public boolean saisirPalet() {
		return saisirPalet(60);
	}

	// =====================================================================
	// 3. RETOUR AU BUT ET RECALAGE SUR LE TERRAIN
	// =====================================================================
	// Remet le robot dans sa direction de départ (face au but adverse).
	public void reprendreCapInitial() {
		moteur.tourner(-moteur.getCap());
	}

	// Orientation réelle du robot (degrés, entre -180 et 180), d'après les roues.
	public double orientationReelle() {
		return normaliserAngle(odometrie.getPose().getHeading());
	}

	// Se tourne face au but adverse avec l'orientation réelle (roues), sans aucun balayage.
	// Deux passes : la 2e corrige ce que la 1re rotation a fait en trop ou en moins.
	public void tournerFaceAuButSansScan() {
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		for (int passe = 0; passe < 2; passe++) {
			double erreur = orientationReelle();
			if (Math.abs(erreur) < 1) {
				break;
			}
			moteur.tourner(-erreur);
		}
		moteur.setCap(orientationReelle()); // le cap mémorisé suit l'orientation réelle
		System.out.println("Face but: " + (int) Math.round(orientationReelle()) + "deg");
	}

	// À peu près face au mur du but adverse : balaye de part et d'autre (aller vers la gauche puis retour
	// vers la droite, pour annuler le retard de l'ultrason) et se tourne vers la direction où le mur est
	// le plus proche, c'est-à-dire la perpendiculaire au mur. Le cap est alors remis à 0.
	// Si le mur n'est pas vu, le robot garde la direction donnée par son cap.
	public void alignerFaceAuMur() {
		int demi = DEMI_ALIGNEMENT_MUR_DEG;
		moteur.tourner(-demi);
		int iG = centreDuMinimum(balayerProfil(2 * demi, false));  // case i -> direction -demi + i
		int iD = centreDuMinimum(balayerProfil(-2 * demi, false)); // case i -> direction +demi - i
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		if (iG < 0 && iD < 0) {
			moteur.tourner(demi);
			System.out.println("Mur: pas vu");
			return;
		}
		double cible;
		if (iG >= 0 && iD >= 0) {
			cible = ((-demi + iG) + (demi - iD)) / 2.0;
		} else if (iG >= 0) {
			cible = -demi + iG;
		} else {
			cible = demi - iD;
		}
		moteur.tourner(cible + demi);
		moteur.setCap(0);
		// recalé sur le mur = vraiment face au but : l'odométrie repart de 0 aussi
		Pose pose = odometrie.getPose();
		pose.setHeading(0);
		odometrie.setPose(pose);
		System.out.println("Mur: recale de " + (int) cible + "deg");
	}

	// Va jusqu'à la ligne de but, entre dans l'en-but, lâche le palet
	// et recule en refermant les pinces.
	public void deposerPaletSurLigneBut() {
		deposerPaletSurLigneBut(VITESSE_LIN_DEFAUT);
	}

	// Comme deposerPaletSurLigneBut(), à la vitesse donnée (cm/s).
	public void deposerPaletSurLigneBut(double vitesse) {
		allerVersCouleur(COULEUR_LIGNE_BUT, vitesse); // s'arrête dès que la ligne blanche est vue
		if (AVANCE_DANS_EN_BUT_CM > 0) {
			moteur.avancer(AVANCE_DANS_EN_BUT_CM);
		}
		moteur.ouvrirPinces(OUVERTURE_PINCES_PALET); // lâche le palet (il est devant le robot, donc dans l'en-but)
		moteur.avancer(-15 - AVANCE_DANS_EN_BUT_CM); // recule pinces ouvertes pour ne pas ramener le palet
		moteur.fermerPinces();
	}

	// Avance jusqu'à détecter la couleur donnée (ou jusqu'à appui sur ENTER, ou 300 cm).
	public void allerVersCouleur(int couleur) {
		allerVersCouleur(couleur, VITESSE_LIN_DEFAUT);
	}

	// Comme allerVersCouleur(couleur), à la vitesse donnée (cm/s).
	public void allerVersCouleur(int couleur, double vitesse) {
		if (!capteur.estCalibre() && !capteur.getCouleur().isFloodlightOn()) {
			capteur.getCouleur().setFloodlight(true);
		}
		moteur.setVitesseLineaire(vitesse);
		moteur.avancerAsync(300);
		int lecturesIdentiques = 0;
		boolean vue = false;
		while (lecturesIdentiques < LECTURES_COULEUR_STABLES && !Button.ENTER.isDown() && moteur.isMoving()) {
			if (capteur.lireCouleur() == couleur) {
				lecturesIdentiques++;
			} else {
				lecturesIdentiques = 0;
			}
			attendre(5);
		}
		moteur.stop();
		vue = lecturesIdentiques >= LECTURES_COULEUR_STABLES;
		System.out.println(vue ? "Ligne vue" : "Ligne PAS vue");
	}
	// Après un but : se place perpendiculairement au mur adverse, rejoint la ligne noire
	// du milieu (à 100 cm du mur de gauche) puis se tourne vers les palets.
	public void rejoindreLigneNoire() {
		reprendreCapInitial();
		moteur.setVitesseRotation(36);
		moteur.tourner(-20);

		List<Float> distancesMur = balayerDistances(40, false);
		int indice = indiceDistanceMinimale(distancesMur, Double.NEGATIVE_INFINITY, PORTEE_MAX_MUR_CM);
		if (indice < 0) {
			indice = 0;
		}
		moteur.tourner(-40 + indice * 40.000 / distancesMur.size() + 5);
		moteur.setCap(0); // le robot est perpendiculaire au mur adverse : on recale le cap

		moteur.setVitesseRotation(72);
		moteur.tourner(90);
		moteur.setVitesseRotation(36);
		Delay.msDelay(500);

		SampleProvider ultrason = capteur.getUltrason().getDistanceMode();
		float[] echantillon = new float[ultrason.sampleSize()];
		float distanceMurGauche = lireDistanceCm(ultrason, echantillon);

		moteur.avancer(distanceMurGauche - DISTANCE_MUR_CM);
		moteur.tourner(90);
	}

	// =====================================================================
	// 4. HOMOLOGATION
	// =====================================================================
	// Homologation, option 1 : depuis la position de départ (face au but adverse),
	// sort de notre en-but puis va jusque dans l'en-but adverse.
	public void homologationBut() {
		moteur.avancer(DEPART_HORS_EN_BUT_CM);
		allerVersCouleur(COULEUR_LIGNE_BUT);
		moteur.avancer(AVANCE_DANS_EN_BUT_CM);
	}

	// Homologation, option 2 : depuis la position de départ (face au but adverse),
	// avance vers le centre, cherche le palet (360), le saisit et le dépose dans l'en-but adverse.
	// Renvoie true si le palet a été saisi et déposé
	public boolean homologationPaletCentre() {
		moteur.avancer(APPROCHE_CENTRE_CM);
		// le palet du centre est DEVANT le robot, alors que la recherche regarde "derrière" (cap 180) :
		// on décale le cap de 180° le temps de la recherche, pour qu'elle regarde devant
		moteur.setCap(moteur.getCap() + 180);
		correctionViseeEnPlus = CORRECTION_VISEE_HOMOLOGATION_DEG;
		verifierToucher = false; // palet vu et rejoint = on va déposer, même si le capteur n'est pas appuyé
		boolean tenu = chercherEtAttraperPalet();
		if (!tenu) {
			moteur.avancer(30); // deuxième chance un peu plus près
			tenu = chercherEtAttraperPalet();
		}
		correctionViseeEnPlus = 0;
		verifierToucher = true;
		moteur.setCap(moteur.getCap() - 180); // on remet le vrai cap (0 = face au but adverse)
		if (!tenu) {
			return false;
		}
		ramenerPaletAuBut(); // face au but, recalage sur le mur, dépôt sur la ligne blanche
		return true;
	}

	// =====================================================================
	// 5. TOURNOI 1v1 ET DÉFENSE (utilisés par TestET, pas par Match)
	// Mêmes étapes que chercherEtAttraperPalet, avec 3 sécurités pour ne jamais aller sur le robot adverse :
	//  1) objet plus large que LARGEUR_MAX_PALET_TOURNOI_DEG -> ignoré ;
	//  2) avant de partir : la cible bouge (robot immobile) -> abandon ;
	//  3) pendant l'approche : l'objet se rapproche plus vite que nous -> stop, recul, abandon.
	// =====================================================================
	// Version tournoi de chercherEtAttraperPalet. robotDetecte dit si l'abandon vient d'un robot.
	public boolean chercherEtAttraperPaletTournoi() {
		robotDetecte = false;
		double capDepart = moteur.getCap();
		float[] profilBrut = balayerProfil(360, true);
		float[] profil = profilBrut.clone();
		for (int a = 0; a < profil.length; a++) {
			double ecart = normaliserAngle(capDepart + a - CAP_ZONE_PALETS_DEG);
			if (Math.abs(ecart) > DEMI_ZONE_PALETS_DEG) {
				profil[a] = Float.POSITIVE_INFINITY;
			}
		}
		// sécurité 1 : largeur
		float[] palet = trouverPaletSansMur(profilBrut, profil, LARGEUR_MAX_PALET_TOURNOI_DEG);
		if (palet == null) {
			System.out.println("Aucun palet vu");
			return false;
		}
		double angle = normaliserAngle(palet[0]);
		double distance = palet[1];
		System.out.println("Palet: " + (int) angle + "deg " + (int) distance + "cm");

		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		moteur.tourner(angle * FACTEUR_VISEE);
		distance = viserFin(distance, DEMI_BALAYAGE_FIN_DEG);
		moteur.tourner(CORRECTION_VISEE_DEG + correctionViseeEnPlus);

		// sécurité 2 : la cible bouge-t-elle ?
		if (cibleBouge()) {
			System.out.println("ROBOT: ca bouge");
			robotDetecte = true;
			return false;
		}

		// sécurité 3 : approche surveillée
		boolean tenu = saisirPaletSurveille(distance + MARGE_APPROCHE_PALET_CM);
		if (robotDetecte) {
			System.out.println("ROBOT: il approche");
			return false;
		}
		System.out.println(tenu ? "Palet saisi" : "Palet rate");
		return tenu;
	}

	// Version tournoi de chercherEtMarquerPalet.
	public boolean chercherEtMarquerPaletTournoi() {
		if (!chercherEtAttraperPaletTournoi()) {
			return false;
		}
		ramenerPaletAuBut();
		return true;
	}

	// Comme saisirPalet, mais surveille l'ultrason pendant l'approche : la distance devrait baisser
	// exactement de ce qu'on a parcouru. Si l'objet est plus proche que prévu (3 mesures d'affilée),
	// c'est qu'il vient vers nous : stop, pinces fermées, recul, et robotDetecte = true.
	// Les mesures sous 20 cm sont ignorées (pinces / capteur bloqué de près).
	private boolean saisirPaletSurveille(double distanceMaxCm) {
		SampleProvider toucher = capteur.getTouche().getTouchMode();
		float[] echToucher = new float[toucher.sampleSize()];
		SampleProvider ultrason = capteur.getUltrason().getDistanceMode();
		float[] echUltrason = new float[ultrason.sampleSize()];
		boolean touche = false;
		int alertes = 0;

		float depart = distanceMediane(ultrason, echUltrason);
		moteur.setPincesOuvertes(false);
		moteur.ouvrirPinces(OUVERTURE_PINCES_SAISIE);
		moteur.setVitesseLineaire(VITESSE_APPROCHE_PALET);
		moteur.debutMesureRotation(); // remet à zéro la distance parcourue
		moteur.avancerAsync(distanceMaxCm);
		while (!Button.ENTER.isDown() && moteur.isMoving()) {
			toucher.fetchSample(echToucher, 0);
			if (echToucher[0] > 0.5f) {
				touche = true;
				break;
			}
			float d = lireDistanceCm(ultrason, echUltrason);
			if (!Float.isInfinite(depart) && !Float.isInfinite(d) && d > 20) {
				double attendu = depart - moteur.distanceDepuisDebut();
				alertes = d < attendu - SEUIL_OBJET_QUI_APPROCHE_CM ? alertes + 1 : 0;
				if (alertes >= 3) {
					robotDetecte = true;
					break;
				}
			}
			attendre(10);
		}
		moteur.stop();
		moteur.fermerPinces();
		moteur.setVitesseLineaire(VITESSE_LIN_DEFAUT);
		if (robotDetecte) {
			moteur.avancer(-RECUL_ROBOT_CM);
			return false;
		}
		return touche || !VERIFIER_PALET_AVEC_TOUCHER || !verifierToucher;
	}

	// Robot immobile : mesure droit devant, attend 0,5 s, remesure. Si la distance a changé, la cible bouge.
	private boolean cibleBouge() {
		SampleProvider ultrason = capteur.getUltrason().getDistanceMode();
		float[] echantillon = new float[ultrason.sampleSize()];
		float d1 = distanceMediane(ultrason, echantillon);
		attendre(500);
		float d2 = distanceMediane(ultrason, echantillon);
		System.out.println("Immobile? " + (Float.isInfinite(d1) ? "-" : String.valueOf((int) d1)) + " -> "
				+ (Float.isInfinite(d2) ? "-" : String.valueOf((int) d2)));
		if (Float.isInfinite(d1) || Float.isInfinite(d2)) {
			return false; // rien de fiable devant : on ne conclut pas
		}
		return Math.abs(d2 - d1) > TOLERANCE_IMMOBILE_CM;
	}

	// Médiane de 5 mesures ultrason (cm) : enlève les mesures parasites.
	private float distanceMediane(SampleProvider ultrason, float[] echantillon) {
		float[] m = new float[5];
		for (int i = 0; i < m.length; i++) {
			m[i] = lireDistanceCm(ultrason, echantillon);
			attendre(30);
		}
		Arrays.sort(m);
		return m[2];
	}

	// Après 6 palets marqués, fait des allers-retours sur la ligne blanche de notre camp
	// pour bloquer les robots adverses qui arrivent avec un palet.
	public void jouerDefense() {
		rejoindreLigneNoire();
		allerVersCouleur(COULEUR_LIGNE_BUT);
		moteur.tourner(90);
		moteur.avancer(DISTANCE_MUR_CM);

		while (!Button.ESCAPE.isDown()) {
			moteur.avancer(-DISTANCE_MUR_CM * 2);
			moteur.avancer(DISTANCE_MUR_CM * 2);
		}
	}

	// =====================================================================
	// 6. BALAYAGE ULTRASON ET ANALYSE DU PROFIL
	// Un balayage donne un profil : profil[a] = distance vue après avoir tourné de a degrés.
	// Le palet visé est l'objet le plus proche ; un objet trop large est un mur.
	// =====================================================================
	// Tourne sur place de angleTotal degrés (positif = vers la gauche, négatif = vers la droite) en mesurant la distance.
	// Résultat : profil[a] = plus petite distance (cm) vue après avoir tourné de a degrés depuis la direction
	// de départ, dans le sens du balayage (Infinity si aucune mesure). L'angle est lu sur les compte-tours des roues.
	// Pour angleTotal = 360, le profil a 360 cases et le robot revient dans sa direction de départ.
	private float[] balayerProfil(int angleTotal, boolean afficher) {
		SampleProvider ultrason = capteur.getUltrason().getDistanceMode();
		float[] echantillon = new float[ultrason.sampleSize()];
		boolean tourComplet = Math.abs(angleTotal) >= 360;
		int taille = tourComplet ? 360 : Math.abs(angleTotal) + 1;
		float[] profil = new float[taille];
		Arrays.fill(profil, Float.POSITIVE_INFINITY);
		int nbMesures = 0;
		int nbMesuresFinies = 0;
		float minimum = Float.POSITIVE_INFINITY;

		moteur.setVitesseRotation(VITESSE_ROT_BALAYAGE);
		moteur.debutMesureRotation();
		moteur.tournerAsync(angleTotal);
		while (moteur.isMoving()) {
			float d = lireDistanceCm(ultrason, echantillon);
			// la mesure date d'un peu avant : on la range à l'angle où le robot était à ce moment-là
			int a = (int) Math.round(Math.max(0, moteur.angleTourneDepuisDebut() - VITESSE_ROT_BALAYAGE * RETARD_ULTRASON_S));
			a = tourComplet ? a % 360 : Math.min(a, taille - 1);
			if (d < profil[a]) {
				profil[a] = d;
			}
			nbMesures++;
			if (!Float.isInfinite(d)) {
				nbMesuresFinies++;
				minimum = Math.min(minimum, d);
			}
			attendre(10);
		}
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);

		if (afficher) {
			// diagnostic : si "vues" est proche de 0, l'ultrason ne voit rien
			System.out.println("Mesures:" + nbMesures + " vues:" + nbMesuresFinies);
			System.out.println("Min: " + (int) minimum + " cm");
			System.out.println("Tour mesure: " + (int) moteur.angleTourneDepuisDebut());
		}
		return profil;
	}

	// Visée fine : balaye de -demiAngle à +demiAngle (vers la gauche) puis revient de +demiAngle à -demiAngle
	// (vers la droite), et se tourne vers le MILIEU des deux positions trouvées. Le retard de l'ultrason
	// décale la première vers la gauche et la seconde vers la droite d'autant : la moyenne l'annule.
	// Seules les mesures à ± TOLERANCE_VISEE_FIN_CM de la distance attendue sont gardées.
	// Renvoie la distance mesurée du palet (ou distanceAttendue si rien n'est retrouvé)
	private double viserFin(double distanceAttendue, int demiAngle) {
		moteur.tourner(-demiAngle);

		// aller vers la gauche : la case i correspond à la direction -demiAngle + i
		float[] versGauche = garderDistance(balayerProfil(2 * demiAngle, false), distanceAttendue);
		float[] trouveG = trouverPlusProche(versGauche, false);
		// retour vers la droite : la case i correspond à la direction +demiAngle - i
		float[] versDroite = garderDistance(balayerProfil(-2 * demiAngle, false), distanceAttendue);
		float[] trouveD = trouverPlusProche(versDroite, false);
		moteur.setVitesseRotation(VITESSE_ROT_DEFAUT);
		// le robot est revenu à -demiAngle

		double cible;
		double distance;
		if (trouveG != null && trouveD != null) {
			cible = ((-demiAngle + trouveG[0]) + (demiAngle - trouveD[0])) / 2;
			distance = Math.min(trouveG[1], trouveD[1]);
		} else if (trouveG != null) {
			cible = -demiAngle + trouveG[0];
			distance = trouveG[1];
		} else if (trouveD != null) {
			cible = demiAngle - trouveD[0];
			distance = trouveD[1];
		} else {
			moteur.tourner(demiAngle); // rien retrouvé : on reprend la direction d'avant
			System.out.println("Vise fin: rien");
			return distanceAttendue;
		}
		moteur.tourner(cible + demiAngle);
		System.out.println("Vise fin: " + (int) cible + "deg " + (int) distance + "cm");
		return distance;
	}

	// Tourne de angle degrés en mesurant la distance en continu.
	// Renvoie la liste des distances (cm) relevées pendant la rotation
	private List<Float> balayerDistances(int angle, boolean afficher) {
		SampleProvider ultrason = capteur.getUltrason().getDistanceMode();
		float[] echantillon = new float[ultrason.sampleSize()];
		List<Float> distances = new ArrayList<Float>();

		moteur.tournerAsync(angle);
		while (moteur.isMoving()) {
			distances.add(lireDistanceCm(ultrason, echantillon));
			if (afficher) {
				int dernier = distances.size() - 1;
				System.out.println(dernier + "- " + distances.get(dernier));
			}
		}
		return distances;
	}

	// Lit une mesure du capteur ultrason et la convertit en cm (Infinity si rien n'est vu).
	private static float lireDistanceCm(SampleProvider source, float[] echantillon) {
		source.fetchSample(echantillon, 0);
		return echantillon[0] * 100;
	}

	// Vrai si la distance est un objet à portée de palet.
	private static boolean aPortee(float d) {
		return !Float.isInfinite(d) && !Float.isNaN(d) && d >= PORTEE_MIN_PALET_CM && d <= PORTEE_MAX_PALET_CM;
	}

	// Trouve l'objet le plus proche dans le profil et renvoie le centre de cet objet
	// (les degrés voisins où la distance reste à moins de TOLERANCE_OBJET_CM du minimum).
	// circulaire : true pour un profil de 360 (le degré 359 touche le degré 0)
	// Renvoie {angle en degrés depuis le début du balayage, distance en cm}, ou null si rien à portée
	private static float[] trouverPlusProche(float[] profil, boolean circulaire) {
		int n = profil.length;
		int iMin = -1;
		for (int i = 0; i < n; i++) {
			if (aPortee(profil[i]) && (iMin < 0 || profil[i] < profil[iMin])) {
				iMin = i;
			}
		}
		if (iMin < 0) {
			return null;
		}
		float dMin = profil[iMin];
		int gauche = etendreObjet(profil, iMin, -1, dMin, circulaire);
		int droite = etendreObjet(profil, iMin, +1, dMin, circulaire);
		return new float[] { (gauche + droite) / 2.0f, dMin };
	}

	// Comme trouverPlusProche, mais si l'objet le plus proche est trop large (il continue sur plus de
	// LARGEUR_MAX_PALET_DEG dans le profil complet), c'est un mur : on l'enlève et on prend le suivant.
	// profilBrut : le profil complet du 360 (pour mesurer la vraie largeur des objets)
	// profilZone : le profil limité à la zone des palets (modifié : les murs y sont effacés)
	private static float[] trouverPaletSansMur(float[] profilBrut, float[] profilZone) {
		return trouverPaletSansMur(profilBrut, profilZone, LARGEUR_MAX_PALET_DEG);
	}

	// Même chose avec une largeur maximale choisie (tournoi : plus stricte pour écarter le robot adverse).
	private static float[] trouverPaletSansMur(float[] profilBrut, float[] profilZone, int largeurMax) {
		for (int essai = 0; essai < 10; essai++) {
			float[] candidat = trouverPlusProche(profilZone, true);
			if (candidat == null) {
				return null;
			}
			int centre = Math.round(candidat[0]);
			int gauche = etendreObjet(profilBrut, centre, -1, candidat[1], true);
			int droite = etendreObjet(profilBrut, centre, +1, candidat[1], true);
			int largeur = droite - gauche + 1;
			// diagnostic à l'écran : angle (0 = face au mur adverse), distance, largeur, décision
			System.out.println("Obj " + (int) normaliserAngle(candidat[0]) + "d " + (int) candidat[1] + "cm l" + largeur
					+ (largeur <= largeurMax ? " PALET" : " MUR"));
			if (largeur <= largeurMax) {
				return candidat;
			}
			for (int i = gauche; i <= droite; i++) {
				profilZone[((i % 360) + 360) % 360] = Float.POSITIVE_INFINITY; // c'est un mur : on l'efface
			}
		}
		return null;
	}

	// Avance depuis depart dans le sens donné tant qu'on reste sur le même objet ; renvoie le dernier degré de l'objet (non ramené).
	private static int etendreObjet(float[] profil, int depart, int sens, float dMin, boolean circulaire) {
		int n = profil.length;
		int dernier = depart;
		int trous = 0;
		for (int k = 1; k < n / 2; k++) {
			int i = depart + sens * k;
			if (!circulaire && (i < 0 || i >= n)) {
				break;
			}
			float d = profil[((i % n) + n) % n];
			if (!Float.isInfinite(d) && d <= dMin + TOLERANCE_OBJET_CM) {
				dernier = i;
				trous = 0;
			} else if (Float.isInfinite(d) && trous < TROUS_MAX_DEG) {
				trous++;
			} else {
				break;
			}
		}
		return dernier;
	}

	// Efface (Infinity) les mesures qui ne sont pas à ± TOLERANCE_VISEE_FIN_CM de la distance attendue.
	private static float[] garderDistance(float[] profil, double distanceAttendue) {
		for (int a = 0; a < profil.length; a++) {
			if (Math.abs(profil[a] - distanceAttendue) > TOLERANCE_VISEE_FIN_CM) {
				profil[a] = Float.POSITIVE_INFINITY;
			}
		}
		return profil;
	}

	// Indice du centre de la zone où la distance est minimale (à TOLERANCE_MUR_CM près), -1 si rien de mesuré.
	private static int centreDuMinimum(float[] profil) {
		float min = Float.POSITIVE_INFINITY;
		for (float d : profil) {
			if (d >= PORTEE_MIN_PALET_CM && d <= PORTEE_MAX_MUR_CM && d < min) {
				min = d;
			}
		}
		if (Float.isInfinite(min)) {
			return -1;
		}
		int premier = -1;
		int dernier = -1;
		for (int i = 0; i < profil.length; i++) {
			if (profil[i] <= min + TOLERANCE_MUR_CM) {
				if (premier < 0) {
					premier = i;
				}
				dernier = i;
			}
		}
		return (premier + dernier) / 2;
	}

	// Cherche l'indice de la plus petite distance comprise dans l'intervalle [min, max[.
	// Renvoie l'indice trouvé, ou -1 si aucune distance ne convient
	private static int indiceDistanceMinimale(List<Float> distances, double min, double max) {
		double meilleure = max;
		int indice = -1;
		for (int j = 0; j < distances.size(); j++) {
			float valeur = distances.get(j);
			if (valeur < meilleure && valeur >= min) {
				meilleure = valeur;
				indice = j;
			}
		}
		return indice;
	}

	// =====================================================================
	// 7. DIAGNOSTICS (tests)
	// =====================================================================
	// Diagnostic brut : fait un 360 et renvoie, pour chaque tranche de 10° (0-9°, 10-19°...), la plus petite
	// distance mesurée en cm (Infinity si rien). Aucun calcul d'objet : ce que voit vraiment le capteur.
	public float[] profilBrutParTranche() {
		float[] profil = balayerProfil(360, false);
		float[] tranches = new float[36];
		for (int t = 0; t < 36; t++) {
			float min = Float.POSITIVE_INFINITY;
			for (int k = 0; k < 10; k++) {
				min = Math.min(min, profil[t * 10 + k]);
			}
			tranches[t] = min;
		}
		return tranches;
	}

	// Diagnostic (ne bouge pas après le tour) : fait un 360 et affiche les objets vus, du plus proche au plus loin :
	// direction (0 = direction de départ, positif = gauche), distance, largeur en degrés.
	// Sert à mesurer la différence entre un palet et un robot adverse.
	public void scannerEtAfficherObjets() {
		float[] profil = balayerProfil(360, false);
		float[] restant = profil.clone();
		LCD.clear();
		for (int n = 0; n < 6; n++) {
			float[] objet = trouverPlusProche(restant, true);
			if (objet == null) {
				break;
			}
			int centre = Math.round(objet[0]);
			int gauche = etendreObjet(profil, centre, -1, objet[1], true);
			int droite = etendreObjet(profil, centre, +1, objet[1], true);
			System.out.println((int) normaliserAngle(objet[0]) + "deg " + (int) objet[1] + "cm l" + (droite - gauche + 1));
			for (int i = gauche - 3; i <= droite + 3; i++) {
				restant[((i % 360) + 360) % 360] = Float.POSITIVE_INFINITY;
			}
		}
	}

	// =====================================================================
	// 8. OUTILS INTERNES
	// =====================================================================
	// Pause qui ignore proprement l'interruption.
	private static void attendre(long ms) {
		try {
			Thread.sleep(ms);
		} catch (InterruptedException e) {
			e.printStackTrace();
		}
	}

	// Ramène un angle entre -180 et 180.
	private static double normaliserAngle(double angle) {
		angle = angle % 360;
		if (angle > 180) {
			angle -= 360;
		} else if (angle <= -180) {
			angle += 360;
		}
		return angle;
	}
}

	
