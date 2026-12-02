#ifndef QCONTROLLERDRAWING_HPP
#define QCONTROLLERDRAWING_HPP

#include <QWidget>
#include <QPainter>
#include <QPainterPath>
#include <QPointF>
#include <QColor>
#include <QString>
#include <QMap>
#include <QVector>
#include <vector>
#include <cmath>
#include <rover_msgs/msg/joy.hpp> // Pour accéder aux constantes de la manette (A, JOYSTICK_LEFT_FRONT, etc.)

// 1. Définir la structure avant la classe QControllerDrawing
struct ButtonOverlay {
    int joyIndex = -1; // Index du bouton dans le message Joy
    float value = 0.0f;
    float threshold = 0.5f;
    QColor activeColor = Qt::yellow;
    int borderWidth = 2;

    QMap<int, QPainterPath> pathsByController;
};

class QControllerDrawing : public QWidget
{
    Q_OBJECT

  public:
    explicit QControllerDrawing(QWidget* parent = nullptr);

    void setJoyData(const std::vector<float>& data);
    void setActiveController(int controllerId); // Pour changer de manette (0 ou 1)

  protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;

  signals:
    void coordinatesClicked(const QString& coordinates);

  private:
    void initButtons(); // Initialise la liste des boutons et leurs positions par manette
    void paintButton(QPainter& painter, const ButtonOverlay& btn) const;
    std::vector<float> _joyData;
    int _activeController = 0;
    QVector<ButtonOverlay> _buttons;
};

#endif