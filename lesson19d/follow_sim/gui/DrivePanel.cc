#include <gz/gui/Plugin.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/int32.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/msgs/world_stats.pb.h>

#include <gz/gui/Application.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <QQuickImageProvider>

class Cameras : public QQuickImageProvider
{
 public:
  Cameras() : QQuickImageProvider(Image) {}
  QImage frame[2];
  QImage requestImage(const QString &id, QSize *size, const QSize &) override
  {
    auto image = frame[id.startsWith("rear") ? 1 : 0];
    if (size) *size = image.size();
    return image;
  }
};

// All input belongs to the Gazebo GUI. The ROS target driver still owns
// cmd_vel and times out if the GUI stops renewing a held control.
class DrivePanel final : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(QString scene READ scene NOTIFY changed)
  Q_PROPERTY(bool loading READ loading NOTIFY changed)
  Q_PROPERTY(int direction READ direction NOTIFY changed)
  Q_PROPERTY(bool paused READ paused NOTIFY changed)
  Q_PROPERTY(QString telemetry READ telemetry NOTIFY updated)

 public:
  DrivePanel()
  {
    this->title = "Target drive";
    cameras = new Cameras;
    gz::gui::App()->Engine()->addImageProvider("target", cameras);
    current = QFileInfo(qEnvironmentVariable("FOLLOW_LAYOUT")).baseName();
    selection = node.Advertise<gz::msgs::StringMsg>("/arena/selection");
    // Re-announce so a detector starting after the GUI also gets the selection.
    connect(&announce, &QTimer::timeout, this, [this] {
      if (!switching && current!="error") publishSelection();
    });
    announce.start(1000);
    node.Subscribe("/target/front", &DrivePanel::front, this);
    node.Subscribe("/target/rear", &DrivePanel::rear, this);
    node.Subscribe("/dashboard/contact", &DrivePanel::contact, this);
    keys = node.Advertise<gz::msgs::Int32>("/target/input");
    node.Subscribe("/world/arena/stats", &DrivePanel::stats, this);
    node.Subscribe("/dashboard/follower", &DrivePanel::receive, this);
    connect(&heartbeat, &QTimer::timeout, this, &DrivePanel::send);
    connect(qApp, &QGuiApplication::applicationStateChanged, this,
        [this](Qt::ApplicationState state) {
          if (state != Qt::ApplicationActive) halt();
        });
    qApp->installEventFilter(this);
  }

  ~DrivePanel() override
  {
    qApp->removeEventFilter(this);
    halt();
  }

  QString scene() const { return current; }
  bool loading() const { return switching; }

  Q_INVOKABLE void choose(QString name)
  {
    if (switching) return;
    QFile file(QFileInfo(qEnvironmentVariable("FOLLOW_LAYOUT")).dir().filePath(name+".json"));
    if (!file.open(QIODevice::ReadOnly)) return;
    auto positions = QJsonDocument::fromJson(file.readAll()).object()["positions"].toArray();
    if (positions.isEmpty()) return;
    switching = true;
    current = name;
    emit cleared();
    control(true);
    QTimer::singleShot(450, this, [this, positions] { place(positions, 12); });
  }

 private:
  // Full reset temporarily recreates Gazebo's user-command services.
  // Wait for the reset clock and retry the idempotent batch during discovery.
  void place(const QJsonArray &positions, int retries)
  {
      gz::msgs::Pose_V poses;
      for (int i=0; i<positions.size(); ++i) {
        auto xyz = positions[i].toArray();
        auto *pose = poses.add_pose();
        pose->set_name("disk"+std::to_string(i));
        pose->mutable_position()->set_x(xyz[0].toDouble());
        pose->mutable_position()->set_y(xyz[1].toDouble());
        pose->mutable_position()->set_z(xyz[2].toDouble());
        pose->mutable_orientation()->set_w(1);
      }
      gz::msgs::Boolean reply;
      bool ok = false;
      if (!isPaused || !atOrigin || !node.Request("/world/arena/set_pose_vector",poses,350,reply,ok)
          || !ok || !reply.data()) {
        if (retries>0) {
          if (retries==6 && (!isPaused || !atOrigin)) control(true);
          QTimer::singleShot(300,this,[this,positions,retries]{ place(positions,retries-1); });
          return;
        }
        current = "error";
      } else {
        publishSelection();
      }
      QTimer::singleShot(250,this,[this] { switching=false; emit changed(); });
  }

 public:
  int direction() const { return code; }
  bool paused() const { return isPaused; }
  QString telemetry() const { return latest; }

  Q_INVOKABLE void drive(int value)
  {
    if (switching || isPaused || value == 83) { halt(); return; }
    code = value;
    send();
    heartbeat.start(80);
    emit changed();
  }

  Q_INVOKABLE void halt()
  {
    heartbeat.stop();
    code = 83;  // S
    send();
    emit changed();
  }

  Q_INVOKABLE void control(bool reset)
  {
    halt();
    if (reset && !switching) { choose(current); return; }
    if (!reset && (switching || current=="error")) return;
    gz::msgs::WorldControl request;
    request.set_pause(reset || !isPaused);
    if (reset) request.mutable_reset()->set_all(true);
    std::function<void(const gz::msgs::Boolean &, const bool)> done =
        [](const gz::msgs::Boolean &reply, bool ok) {
          if (!ok || !reply.data()) qWarning() << "Arena control request failed";
        };
    node.Request("/world/arena/control", request, done);
  }

 signals:
  void changed();
  void updated();
  void cleared();
  void photo(int camera);
  void touch();
  void timing(double seconds, double rate);

 private:
  bool eventFilter(QObject *, QEvent *event) override
  {
    if (event->type() != QEvent::KeyPress && event->type() != QEvent::KeyRelease)
      return false;
    auto *key = static_cast<QKeyEvent *>(event);
    const int k = key->key();
    if (k != Qt::Key_W && k != Qt::Key_A && k != Qt::Key_D &&
        k != Qt::Key_S && k != Qt::Key_Space) return false;
    if (key->isAutoRepeat()) return true;
    if (event->type() == QEvent::KeyPress) drive(k == Qt::Key_Space ? 83 : k);
    else if (code == k) halt();
    return true;
  }

  void publishSelection()
  {
    gz::msgs::StringMsg msg;
    msg.set_data(current.toStdString());
    selection.Publish(msg);
  }

  void send()
  {
    gz::msgs::Int32 msg;
    msg.set_data(code);
    keys.Publish(msg);
  }

  void front(const gz::msgs::Image &m) { image(m,0); }
  void rear(const gz::msgs::Image &m) { image(m,1); }
  void image(const gz::msgs::Image &m,int index)
  {
    if (m.width()!=320 || m.height()!=180 || m.data().size()!=320*180*3) return;
    QImage copy = QImage(reinterpret_cast<const uchar *>(m.data().data()),
                         320,180,960,QImage::Format_RGB888).copy();
    QMetaObject::invokeMethod(this,[this,index,copy] {
      if (switching) return;
      cameras->frame[index]=copy;
      emit photo(index);
    },Qt::QueuedConnection);
  }

  void contact(const gz::msgs::StringMsg &)
  {
    QMetaObject::invokeMethod(this,[this]{emit touch();},Qt::QueuedConnection);
  }

  void stats(const gz::msgs::WorldStatistics &msg)
  {
    QMetaObject::invokeMethod(this, [this, pausedNow=msg.paused(),
        seconds=msg.sim_time().sec()+msg.sim_time().nsec()*1e-9, rate=msg.real_time_factor()] {
      atOrigin = seconds < .01;
      emit timing(seconds,rate);
      if (isPaused == pausedNow) return;
      isPaused = pausedNow;
      if (isPaused) halt();
      emit changed();
    }, Qt::QueuedConnection);
  }

  void receive(const gz::msgs::StringMsg &msg)
  {
    QMetaObject::invokeMethod(this, [this, json=QString::fromStdString(msg.data())] {
      latest = json;
      emit updated();
    }, Qt::QueuedConnection);
  }

  Cameras *cameras;
  QString current;
  bool switching = false;
  bool atOrigin = false;
  gz::transport::Node::Publisher selection;
  int code = 83;
  bool isPaused = true;
  QString latest = "{}";
  QTimer heartbeat, announce;
  gz::transport::Node::Publisher keys;
  gz::transport::Node node;
};

GZ_ADD_PLUGIN(DrivePanel, gz::gui::Plugin)
#include "DrivePanel.moc"
