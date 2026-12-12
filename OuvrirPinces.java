import lejos.hardware.motor.Motor;

// Petit programme pour ouvrir un peu les pinces (changer la valeur pour ouvrir plus ou moins).
public class OuvrirPinces {

	public static void main(String[] args) {
		Motor.D.setSpeed(1000);
		Motor.D.rotate(500); // positif = ouvrir ; 1200 = ouverture complète
	}
}
