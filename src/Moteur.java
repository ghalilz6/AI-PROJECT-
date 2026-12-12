import lejos.hardware.motor.Motor;
import lejos.robotics.RegulatedMotor;
import lejos.robotics.chassis.Chassis;
import lejos.robotics.chassis.Wheel;
import lejos.robotics.chassis.WheeledChassis;
import lejos.robotics.navigation.MovePilot;

// La classe Moteur : déplacements du robot (roue gauche = moteur B, roue droite = moteur A,
// pilotées par un MovePilot), suivi du cap et commande des pinces (moteur D).
//
// Les vitesses demandées sont limitées à ce que les moteurs peuvent vraiment suivre avec
// la batterie du moment. Quand les piles baissent, un moteur n'arrive plus à suivre la
// vitesse demandée : il prend du retard, le robot tourne, puis ce moteur "rattrape" seul
// en fin de mouvement (une roue qui semble accélérer).
public class Moteur {

	private static final double DIAMETRE_ROUE_CM = 5.6;
	// distance centre du robot -> roue (réglage des rotations)
	// 6.65 -> ~372° pour un 360 ; 6.43 -> ~355° ; entre les deux : 6.50
	// trop de rotation -> diminuer ; pas assez -> augmenter (0.1 ≈ 5° sur un tour)
	private static final double DEMI_ECARTEMENT_CM = 6.57; // 6.50 : le 360 s arrêtait ~4° trop tôt
	private static final int VITESSE_PINCES = 1000;       // deg/s
	private static final int OUVERTURE_PINCES_DEFAUT = 800;
	// Serrage : à la fermeture, les pinces vont SERRAGE_PINCES degrés plus loin que leur position de départ,
	// pour bien tenir le palet. Pas assez serré -> augmenter ; trop serré -> diminuer.
	private static final int SERRAGE_PINCES = 0; // on referme exactement de ce qu on a ouvert (800), retour à la position de départ

	private final MovePilot pilote;

	// angle du robot par rapport à sa direction de départ, entre -180 et 180
	// (0 = face au but adverse, positif = vers la gauche)
	private double cap = 0;

	private boolean pincesOuvertes = false;
	private int vitessePinces = VITESSE_PINCES; // deg/s, modifiable pour un test (premier palet)
	private int ouverturePinces = OUVERTURE_PINCES_DEFAUT; // degrés réellement parcourus à l'ouverture
	private int positionDepartPinces = 0; // compte-tours du moteur D quand les pinces sont fermées au démarrage

	// Constructeur.
	public Moteur() {
		Wheel roueGauche = WheeledChassis.modelWheel((RegulatedMotor) Motor.B, DIAMETRE_ROUE_CM).offset(-DEMI_ECARTEMENT_CM);
		Wheel roueDroite = WheeledChassis.modelWheel((RegulatedMotor) Motor.A, DIAMETRE_ROUE_CM).offset(DEMI_ECARTEMENT_CM);
		Chassis chassis = new WheeledChassis(new Wheel[] { roueGauche, roueDroite }, WheeledChassis.TYPE_DIFFERENTIAL);
		pilote = new MovePilot(chassis);
		positionDepartPinces = Motor.D.getTachoCount(); // pinces fermées au démarrage = position de référence
	}

	public MovePilot getPilot() {
		return pilote;
	}

	// ---------- Cap ----------

	// Ajoute angle au cap et le ramène entre -180 et 180
	// (ainsi tourner(-getCap()) prend toujours le chemin le plus court).
	private void ajouterAuCap(double angle) {
		cap = (cap + angle) % 360;
		if (cap > 180) {
			cap -= 360;
		} else if (cap <= -180) {
			cap += 360;
		}
	}

	// Renvoie le cap en degrés (0 si le robot regarde le but adverse).
	public double getCap() {
		return cap;
	}

	// Force le cap en degrés (utile pour recaler le robot, par exemple contre un mur).
	public void setCap(double cap) {
		this.cap = 0;
		ajouterAuCap(cap);
	}

	// ---------- Mesure d'une rotation sur les roues ----------

	private int tachoA0 = 0;
	private int tachoB0 = 0;

	// Mémorise la position des roues avant une rotation sur place.
	public void debutMesureRotation() {
		tachoA0 = Motor.A.getTachoCount();
		tachoB0 = Motor.B.getTachoCount();
	}

	// Angle (degrés, toujours positif) dont le robot a tourné sur place depuis debutMesureRotation(),
	// calculé avec les compte-tours des roues : angle robot = angle roue x rayon roue / demi-écartement.
	public double angleTourneDepuisDebut() {
		double roue = (Math.abs(Motor.A.getTachoCount() - tachoA0) + Math.abs(Motor.B.getTachoCount() - tachoB0)) / 2.0;
		return roue * (DIAMETRE_ROUE_CM / 2) / DEMI_ECARTEMENT_CM;
	}

	// Distance (cm, toujours positive) parcourue en ligne droite depuis debutMesureRotation(), lue sur les roues.
	public double distanceDepuisDebut() {
		double roue = (Math.abs(Motor.A.getTachoCount() - tachoA0) + Math.abs(Motor.B.getTachoCount() - tachoB0)) / 2.0;
		return roue / 360.0 * Math.PI * DIAMETRE_ROUE_CM;
	}

	// ---------- Déplacements ----------

	// Tourne de angle degrés (positif = gauche) et attend la fin du mouvement.
	public void tourner(double angle) {
		pilote.rotate(angle);
		ajouterAuCap(angle);
	}

	// Lance la rotation sans attendre la fin (utiliser isMoving() pour suivre).
	public void tournerAsync(double angle) {
		pilote.rotate(angle, true);
		ajouterAuCap(angle);
	}

	// Avance de distanceCm (négatif = recule) et attend la fin du mouvement.
	public void avancer(double distanceCm) {
		pilote.travel(distanceCm);
	}

	// Lance l'avance sans attendre la fin (utiliser isMoving() pour suivre).
	public void avancerAsync(double distanceCm) {
		pilote.travel(distanceCm, true);
	}

	public boolean isMoving() {
		return pilote.isMoving();
	}

	public void stop() {
		pilote.stop();
	}

	// ---------- Vitesses ----------

	public void setVitesseLineaire(double cmParSeconde) {
		pilote.setLinearSpeed(Math.min(cmParSeconde, vitesseLineaireMax()));
	}

	// Part de la vitesse maximale des moteurs (selon la batterie) qu'on s'autorise : marge pour la régulation.
	static final double MARGE_REGULATION = 0.85;

	// Vitesse maximale d'une roue (degrés/s) que les DEUX moteurs peuvent tenir, avec la marge.
	public static double vitesseRoueMax() {
		return MARGE_REGULATION * Math.min(Motor.A.getMaxSpeed(), Motor.B.getMaxSpeed());
	}

	// Vitesse linéaire maximale sûre (cm/s) avec la batterie actuelle.
	public static double vitesseLineaireMax() {
		return vitesseRoueMax() / 360.0 * Math.PI * DIAMETRE_ROUE_CM;
	}

	// Vitesse de rotation maximale sûre (degrés/s) avec la batterie actuelle.
	public static double vitesseRotationMax() {
		return vitesseRoueMax() * (DIAMETRE_ROUE_CM / 2) / DEMI_ECARTEMENT_CM;
	}

	public void setVitesseRotation(double degParSeconde) {
		pilote.setAngularSpeed(Math.min(degParSeconde, vitesseRotationMax()));
	}

	// ---------- Pinces ----------

	// Indique à la classe si les pinces sont ouvertes (sans les bouger).
	// À utiliser au démarrage si les pinces ne sont pas dans l'état prévu.
	public void setPincesOuvertes(boolean pincesOuvertes) {
		this.pincesOuvertes = pincesOuvertes;
	}

	// Ouvre les pinces à degres au-delà de leur position de départ (position repérée sur le compte-tours,
	// donc toujours la même ouverture, même si elles étaient un peu plus serrées avant).
	public void ouvrirPinces(int degres) {
		Motor.D.setSpeed(vitessePinces);
		int avant = Motor.D.getTachoCount();
		Motor.D.rotateTo(positionDepartPinces + degres); // bloquant
		ouverturePinces = Motor.D.getTachoCount() - avant;
		pincesOuvertes = true;
	}

	// Vitesse des pinces (deg/s) ; VITESSE_PINCES par défaut.
	public void setVitessePinces(int degParSeconde) {
		vitessePinces = degParSeconde;
	}

	public void vitessePincesParDefaut() {
		vitessePinces = VITESSE_PINCES;
	}

	// Comme fermerPinces(), mais rend la main tout de suite (le robot peut continuer d'avancer pendant la fermeture).
	public void fermerPincesSansAttendre() {
		if (!pincesOuvertes) {
			return;
		}
		Motor.D.setSpeed(vitessePinces);
		Motor.D.rotateTo(positionDepartPinces - SERRAGE_PINCES, true);
		pincesOuvertes = false;
	}

	public void attendrePinces() {
		Motor.D.waitComplete();
	}

	// Renvoie de combien de degrés le moteur des pinces a réellement tourné à la dernière ouverture.
	public int getOuverturePinces() {
		return ouverturePinces;
	}

	// Referme les pinces SERRAGE_PINCES degrés plus loin que leur position de départ pour serrer le palet.
	// Si le palet (ou la butée) bloque avant, le moteur s'arrête là.
	public void fermerPinces() {
		if (!pincesOuvertes) {
			return;
		}
		Motor.D.setSpeed(vitessePinces);
		Motor.D.rotateTo(positionDepartPinces - SERRAGE_PINCES);
		pincesOuvertes = false;
	}
}
