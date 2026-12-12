#pragma once

class QQuickItem;

// Create a read-only overlay in the 3D viewport, independent of camera scaling.
QQuickItem *createSensorPanel(QQuickItem *viewport);
