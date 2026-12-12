import lejos.hardware.motor.Motor;

// Ferme les pinces quand elles sont restées ouvertes.
public class FermerPinces {

	public static void main(String[] args) {
		Motor.D.setSpeed(1000);
		Motor.D.rotate(-300); // négatif = fermer ; mets -300 si elles sont à moitié ouvertes
	}
}
