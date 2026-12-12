#include "SensorPanel.hh"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>

#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/world_stats.pb.h>
#include <gz/transport/Node.hh>
#include <QKeyEvent>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QQmlProperty>
#include <QPointer>
#include <QQuickItem>
#include <QQuickWindow>
#include <QTimer>
#include <QWheelEvent>
#include <gz/gui/Application.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/Plugin.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>

namespace render = gz::rendering;
namespace events = gz::gui::events;
using Clock = std::chrono::steady_clock;

// All camera access stays on Gazebo's render thread. Qt only sends input
// and samples the frame counter for the small on-screen display.
class CircuitView final : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(int fps READ Fps NOTIFY changed)
  Q_PROPERTY(double speed READ Speed NOTIFY changed)
  Q_PROPERTY(double rate READ Rate NOTIFY changed)

  enum View { Free, Follow, Map };
  std::atomic<int> mode{Follow}, requested{Follow}, wheel{0}, frames{0};
  std::atomic<bool> left{false}, right{false};
  std::atomic<double> speed{0}, rate{0};
  gz::transport::Node node;
  QPointer<QQuickItem> sensors;
  int fps = 0;
  Clock::time_point lastFrame{}, lastCount = Clock::now();
  double angle = 0, distance = 1.45, heading = 0;
  bool haveHeading = false;
  std::weak_ptr<render::Camera> userCamera;
  std::weak_ptr<render::Visual> vehicle;

 public:
  Q_INVOKABLE void toggleSensors()
  {
    if (sensors)
      sensors->setVisible(!sensors->isVisible());
  }

  int Fps() const { return fps; }
  double Speed() const { return speed.load(); }
  double Rate() const { return rate.load(); }

 private:
  static QQuickItem *renderSurface(QQuickItem *item)
  {
    // Gazebo reparents plugin cards visually, outside the QObject tree.
    if (item->objectName() == "rw")
      return item;
    for (auto child : item->childItems())
      if (auto surface = renderSurface(child))
        return surface;
    return nullptr;
  }

  // MinimalScene anchors its render surface to the viewport. Scale just
  // that surface so the HUD, menus and sensor images keep their resolution.
  void configureViewport(QQuickWindow *window)
  {
    bool valid = false;
    const int limit = qEnvironmentVariableIntValue("RC_RENDER_WIDTH", &valid);
    auto surface = renderSurface(window->contentItem());
    if (!surface || !surface->parentItem())
    {
      qWarning() << "Circuit view using native resolution: render surface unavailable";
      return;
    }
    auto view = surface->parentItem();
    sensors = createSensorPanel(view);
    sensors->setParent(this);
    if (!valid || limit <= 0)
      return;
    const auto resize = [surface, view, limit] {
      const double scale = std::max(1.0, view->width() / limit);
      const double dx = view->width() * (1 - 1 / scale) * 0.5;
      const double dy = view->height() * (1 - 1 / scale) * 0.5;
      QQmlProperty::write(surface, "anchors.leftMargin", dx);
      QQmlProperty::write(surface, "anchors.rightMargin", dx);
      QQmlProperty::write(surface, "anchors.topMargin", dy);
      QQmlProperty::write(surface, "anchors.bottomMargin", dy);
      surface->setScale(scale);
    };
    connect(view, &QQuickItem::widthChanged, surface, resize);
    connect(view, &QQuickItem::heightChanged, surface, resize);
    resize();
    qInfo() << "Circuit view render width limit" << limit;
  }

  void onOdometry(const gz::msgs::Odometry &odom)
  {
    speed = std::abs(odom.twist().linear().x());
  }

  void onStats(const gz::msgs::WorldStatistics &stats)
  {
    rate = stats.paused() ? 0 : stats.real_time_factor();
  }

  void orbit(int direction, bool pressed)
  {
    (direction < 0 ? left : right) = pressed;
    if (pressed && mode == Free)
      requested = Follow;
  }

 signals:
  void changed();

 protected:
  void LoadConfig(const tinyxml2::XMLElement *) override
  {
    node.Subscribe("/model/gazebo_truck/odometry", &CircuitView::onOdometry, this);
    node.Subscribe("/world/obstacle_course/stats", &CircuitView::onStats, this);
    auto window = gz::gui::App()->findChild<gz::gui::MainWindow *>();
    window->installEventFilter(this);
    window->QuickWindow()->installEventFilter(this);
    auto quick = window->QuickWindow();
    QTimer::singleShot(0, this, [this, quick] { configureViewport(quick); });
    auto timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] {
      const auto now = Clock::now();
      fps = std::lround(frames.exchange(0) / std::chrono::duration<double>(now - lastCount).count());
      lastCount = now;
      emit changed();
    });
    timer->start(500);
  }

  bool eventFilter(QObject *obj, QEvent *event) override
  {
    const auto type = event->type();
    if (type == events::Render::kType)
      updateView();
    else if (type == events::DragOnScene::kType)
      mode = Free;
    else if (type == QEvent::WindowDeactivate || type == QEvent::FocusOut)
    {
      left = false;
      right = false;
    }
    else if (type == QEvent::Wheel && mode != Free)
    {
      wheel += static_cast<QWheelEvent *>(event)->angleDelta().y();
      return true;
    }
    else if (type == QEvent::KeyPress || type == QEvent::KeyRelease)
    {
      const auto key = static_cast<QKeyEvent *>(event);
      const bool down = type == QEvent::KeyPress;
      if (down && (key->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)))
        return false;
      switch (key->key())
      {
        case Qt::Key_V:
          if (down && !key->isAutoRepeat())
            toggleSensors();
          return true;
        case Qt::Key_Q:
        case Qt::Key_E:
          if (!key->isAutoRepeat())
            orbit(key->key() == Qt::Key_Q ? -1 : 1, down);
          return true;
        case Qt::Key_F:
        case Qt::Key_R:
          if (down && !key->isAutoRepeat())
            requested = key->key() == Qt::Key_F ? Follow : Map;
          return true;
      }
    }
    return QObject::eventFilter(obj, event);
  }

 private:
  void updateView()
  {
    ++frames;
    const auto now = Clock::now();
    const double dt = std::min(0.05, std::chrono::duration<double>(now - lastFrame).count());
    lastFrame = now;
    auto camera = userCamera.lock();
    auto car = vehicle.lock();
    if (!camera || !car)
    {
      auto scene = render::sceneFromFirstRenderEngine();
      if (!scene || !scene->IsInitialized())
        return;
      for (unsigned i = 0; !camera && i < scene->SensorCount(); ++i)
      {
        auto sensor = scene->SensorByIndex(i);
        if (sensor && sensor->HasUserData("user-camera"))
          camera = std::dynamic_pointer_cast<render::Camera>(sensor);
      }
      if (camera && userCamera.expired())
      {
        if (auto context = QOpenGLContext::currentContext())
        {
          const auto gpu = context->functions()->glGetString(GL_RENDERER);
          qInfo() << "Circuit view renderer" << reinterpret_cast<const char *>(gpu);
        }
      }
      userCamera = camera;
      car = scene->VisualByName("gazebo_truck");
      vehicle = car;
      if (!camera || !car)
        return;
    }

    const int next = requested.exchange(-1);
    if (next >= 0)
    {
      mode = next;
      angle = 0;
      distance = next == Map ? 1.0 : 1.45;
      haveHeading = false;
    }
    if (mode == Free)
      return;
    // Time-based rotation and shortest-path yaw smoothing prevent a jump
    // when the car's heading crosses +/- pi.
    angle += (int(right.load()) - int(left.load())) * 1.8 * dt;
    const double zoom = std::exp(-wheel.exchange(0) / 1000.0);
    const bool map = mode == Map;
    distance = std::clamp(distance * zoom, map ? 0.32 : 0.65, map ? 1.6 : 5.0);
    auto target = car->WorldPosition();
    const double yaw = car->WorldRotation().Yaw();
    if (!haveHeading)
      heading = yaw;
    heading += std::remainder(yaw - heading, 2 * M_PI) * (1 - std::exp(-10 * dt));
    haveHeading = true;
    double radius = distance;
    if (map)
    {
      target.Set(4.25, 3.6, 0);
      const double halfWidth = std::max(8.5, 5.6 * camera->AspectRatio());
      radius *= halfWidth / std::tan(camera->HFOV().Radian() * 0.5) + 1.8;
    }
    else
    {
      target += gz::math::Vector3d(0.22 * std::cos(heading), 0.22 * std::sin(heading), 0.045);
    }
    gz::math::Quaterniond rotation(0, map ? 1.25 : 0.44, (map ? M_PI_2 : heading) + angle);
    camera->SetWorldPose({target - rotation.RotateVector({radius, 0, 0}), rotation});
  }
};

GZ_ADD_PLUGIN(CircuitView, gz::gui::Plugin)
#include "CircuitView.moc"
