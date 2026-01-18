/*package frc.robot.util;

import edu.wpi.first.networktables.NetworkTable.TableEventListener;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.NetworkTableListener;

// See:  https://docs.wpilib.org/en/stable/docs/software/networktables/listening-for-change.html
// And this: https://github.wpilib.org/allwpilib/docs/release/java/edu/wpi/first/networktables/NetworkTable.TableEventListener.html

public class LimelightListener implements TableEventListener {
  @Override
  public void valueChanged(
      NetworkTable table,
      String key,
      NetworkTableEntry entry,
      int flags) {
    // Implement your logic here to handle the value change
    System.out.println("Value changed in table: " + table.getName() + ", key: " + key + ", new value: " + entry.getValue());
  }

@Override
public void accept(NetworkTable table, String key, NetworkTableEvent event) {
	// TODO Auto-generated method stub
	throw new UnsupportedOperationException("Unimplemented method 'accept'");
}
}
*/