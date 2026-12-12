#include "SensorPanel.hh"

#include <algorithm>
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>

#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMouseEvent>
#include <QPainter>
#include <QQuickPaintedItem>
#include <QTimer>

namespace
{
using Camera = sensor_msgs::msg::CompressedImage;
using Json = std_msgs::msg::String;

// Sample only the newest message at each UI tick. No ROS executor, second
// classifier or queue of decoded frames is needed in the Gazebo client.
template<class Message>
auto listen(rclcpp::Node &node, const char *topic)
{
  return node.create_subscription<Message>(
      topic, rclcpp::QoS(1).best_effort(), [](const Message &) {});
}

struct Reading
{
  rclcpp::Subscription<Json>::SharedPtr sub;
  QElapsedTimer last;
  QJsonObject data;

  void read()
  {
    Json message;
    rclcpp::MessageInfo info;
    if (sub->take(message, info))
    {
      const auto object = QJsonDocument::fromJson(
          QByteArray::fromStdString(message.data)).object();
      if (object.contains("evidence"))
      {
        const auto state = object["freshness"].toObject()["state"].toString();
        data = state == "fresh" ? object["evidence"].toObject() : QJsonObject{};
      }
      else
        data = object;
      last.start();
    }
    else if (last.isValid() && last.elapsed() > 1000)
      data = {};
  }
};

struct Feeds
{
  explicit Feeds(rclcpp::Node &node)
      : camera(listen<Camera>(node, "/decision/preview/camera")),
        lidar{listen<Json>(node, "/decision/evidence/lidar")},
        imu{listen<Json>(node, "/decision/evidence/imu")},
        odom{listen<Json>(node, "/decision/evidence/odometry")},
        contact{listen<Json>(node, "/decision/evidence/contact")},
        state{listen<Json>(node, "/decision/state")} {}

  rclcpp::Subscription<Camera>::SharedPtr camera;
  Reading lidar, imu, odom, contact, state;
  QElapsedTimer lastFrame;
  QImage frame;

  void read()
  {
    Camera message;
    rclcpp::MessageInfo info;
    if (camera->take(message, info))
    {
      frame = QImage::fromData(message.data.data(), message.data.size(), "JPEG");
      lastFrame.start();
    }
    else if (lastFrame.isValid() && lastFrame.elapsed() > 1000)
      frame = {};
    for (auto reading : {&lidar, &imu, &odom, &contact, &state})
      reading->read();
  }
};

class SensorPanel final : public QQuickPaintedItem
{
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<Feeds> feeds;
  QTimer timer;

  void syncVisibility()
  {
    if (!isVisible())
    {
      qInfo() << "Circuit sensor panel closed";
      timer.stop();
      feeds.reset();  // The camera node also stops JPEG encoding with no readers.
      return;
    }
    if (feeds)
      return;
    try
    {
      if (!node)
      {
        context = std::make_shared<rclcpp::Context>();
        context->init(0, nullptr);
        rclcpp::NodeOptions options;
        options.context(context).enable_rosout(false).start_parameter_services(false)
            .start_parameter_event_publisher(false);
        node = std::make_shared<rclcpp::Node>("circuit_sensors", options);
      }
      feeds = std::make_unique<Feeds>(*node);
      qInfo() << "Circuit sensor panel opened";
      timer.start(80);
    }
    catch (const std::exception &e)
    {
      qWarning() << "Cannot open circuit sensor feeds" << e.what();
    }
    update();
  }

 public:
  explicit SensorPanel(QQuickItem *view) : QQuickPaintedItem(view)
  {
    setWidth(280);
    setHeight(498);
    setZ(5);
    setTransformOrigin(TopRight);
    setAcceptedMouseButtons(Qt::LeftButton);
    const auto position = [this, view] {
      setX(view->width() - width() - 12);
      setY(12);
      setScale(std::clamp(std::min((view->height() - 24) / height(),
                                  view->width() * 0.4 / width()), 0.0, 1.0));
    };
    connect(view, &QQuickItem::widthChanged, this, position);
    connect(view, &QQuickItem::heightChanged, this, position);
    position();
    connect(this, &QQuickItem::visibleChanged, this, [this] { syncVisibility(); });
    connect(&timer, &QTimer::timeout, this, [this] {
      if (!feeds)
        return;
      feeds->read();
      update();
    });
    syncVisibility();
  }

  void mousePressEvent(QMouseEvent *event) override
  {
    if (event->y() < 38 && event->x() > 218)
      setVisible(false);
    event->accept();
  }

  void paint(QPainter *p) override
  {
    const QColor white("#f1f6fc"), muted("#a5bdcf"), green("#72edbf");
    const QColor orange("#ffb060"), grid("#304457");
    p->setRenderHint(QPainter::Antialiasing);
    p->setRenderHint(QPainter::SmoothPixmapTransform);
    p->setPen(QColor("#425365"));
    p->setBrush(QColor(15, 24, 36, 245));
    p->drawRoundedRect(QRectF(0.5, 0.5, 279, 497), 10, 10);
    auto label = [p](int x, int y, const QString &s, QColor color, int px = 12,
                     bool bold = false) {
      auto font = p->font();
      font.setPixelSize(px);
      font.setBold(bold);
      p->setFont(font);
      p->setPen(color);
      p->drawText(x, y, s);
    };
    label(13, 24, "Front camera", white, 14, true);
    label(229, 24, "[V]", muted, 12, true);
    label(254, 25, "×", white, 18);
    if (!feeds)
    {
      label(14, 64, "Sensor feeds unavailable", orange);
      return;
    }
    const QRect camera(12, 36, 256, 192);
    if (feeds->frame.isNull())
    {
      p->fillRect(camera, QColor("#0a111b"));
      label(65, 134, "Waiting for camera…", muted);
    }
    else
      p->drawImage(camera, feeds->frame);
    const auto lidar = feeds->lidar.data;
    const auto points = lidar["points_base_link"].toArray();
    label(13, 253, "LiDAR", white, 14, true);
    label(155, 253, lidar.isEmpty() ? "No scan" :
          QString("Hits  %1   /   8 m").arg(points.size()), muted);
    // Vehicle axes are +X forward, +Y left. Show all returns in the 180° scan.
    const QPointF origin(140, 389);
    constexpr double pixelsPerMeter = 15;
    p->setPen(grid);
    p->setBrush(Qt::NoBrush);
    p->drawLine(20, 389, 260, 389);
    p->drawLine(140, 269, 140, 389);
    for (int meters : {2, 4, 6, 8})
    {
      const int r = meters * pixelsPerMeter;
      p->drawArc(QRectF(140-r, 389-r, 2*r, 2*r), 0, 180*16);
    }
    label(146, 338, "4 m", muted, 10);
    label(13, 405, "L", muted, 10);
    label(258, 405, "R", muted, 10);
    p->setPen(Qt::NoPen);
    p->setBrush(green);
    p->drawPolygon(QPolygonF({{140, 378}, {134, 392}, {140, 389}, {146, 392}}));
    p->setBrush(orange);
    for (const auto &v : points)
    {
      const auto point = v.toObject();
      const auto x = point["x_m"].toDouble(), y = point["y_m"].toDouble();
      if (x >= 0 && x <= 8.2 && std::abs(y) <= 8.2)
        p->drawEllipse(origin - QPointF(y, x) * pixelsPerMeter, 2.5, 2.5);
    }
    const QJsonValue front = lidar["sectors"].toObject()["front_m"];
    label(73, 411, "Front", muted);
    label(127, 411, lidar.isEmpty() ? "—" : front.isDouble() ?
          QString::number(front.toDouble(), 'f', 2) + " m" : "Clear", white, 13, true);
    p->setPen(grid);
    p->drawLine(12, 424, 268, 424);
    const auto metric = [](QJsonValue value, const QString &unit) {
      return value.isDouble() ? QString::number(value.toDouble(), 'f', 2) + unit : QString("—");
    };
    label(13, 444, "Route", muted);
    label(140, 444, "IMU yaw rate", muted);
    label(13, 462, metric(feeds->odom.data["route_progress_m"], " m"), white, 14, true);
    label(140, 462, metric(feeds->imu.data["yaw_rate_rad_s"], " rad/s"), white, 14, true);
    const QJsonValue contact = feeds->contact.data["non_ground_collision"];
    label(13, 485, feeds->state.data["behavior"].toString("—").replace('_', ' '), green, 11, true);
    label(187, 485, !contact.isBool() ? "—" : contact.toBool() ? "Contact" : "No contact",
          contact.toBool() ? orange : muted, 11);
  }
};
}  // namespace

QQuickItem *createSensorPanel(QQuickItem *viewport)
{
  return new SensorPanel(viewport);
}
