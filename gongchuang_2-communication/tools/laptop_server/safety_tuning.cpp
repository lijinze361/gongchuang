#include "safety_tuning.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <vector>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QGridLayout>
#include <QGroupBox>
#include <QImageReader>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMouseEvent>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QTcpServer>
#include <QToolTip>
#include <QUrlQuery>
#include <QVBoxLayout>
#include <opencv2/imgproc.hpp>

class SafetyFrame : public QWidget {
public:
  std::function<void(QRect)> onSelection;
  explicit SafetyFrame() { setMinimumSize(96, 64); }
  void clearSelection() {
    selection_ = {};
    dragging_ = false;
  }
  void setImage(const QImage &image, const QString &badge = {}, const QString &stage = {}) {
    stage_ = stage;
    if (image.size() != image_.size()) clearSelection();
    image_ = image;
    badge_ = badge;
    update();
  }

protected:
  void paintEvent(QPaintEvent *) override {
    QPainter painter(this);
    painter.fillRect(rect(), Qt::white);
    if (image_.isNull()) {
      painter.setPen(QColor("#748194"));
      painter.drawText(rect(), Qt::AlignCenter, "暂无画面");
      return;
    }
    const auto target = imageRect();
    painter.drawImage(target, image_);
    if (!badge_.isEmpty()) {
      const auto metrics = painter.fontMetrics();
      const auto width = std::min(target.width(), double(metrics.horizontalAdvance(badge_) + 16));
      const QRectF box(target.right() - width, target.top(), width, metrics.height() + 6);
      painter.fillRect(box, Qt::white);
      painter.setPen(QColor("#263548"));
      painter.drawText(box, Qt::AlignCenter, metrics.elidedText(badge_, Qt::ElideRight, int(width) - 12));
    }
    if (!stage_.isEmpty()) {
      auto font = painter.font();
      font.setBold(true);
      font.setPixelSize(17);
      const QFontMetrics metrics(font);
      const auto label = metrics.elidedText(stage_, Qt::ElideRight, std::max(0, int(target.width()) - 12));
      QPainterPath text;
      text.addText(target.left() + 6, target.top() + metrics.ascent() + 4, font, label);
      painter.save();
      painter.setClipRect(target);
      painter.setRenderHint(QPainter::Antialiasing);
      painter.strokePath(text, QPen(QColor(25, 25, 25), 2));
      painter.fillPath(text, QColor("#ffe04a"));
      painter.restore();
    }
    if (selection_.isEmpty()) return;
    const double scale = target.width() / image_.width();
    const QRectF box(target.x() + selection_.x() * scale, target.y() + selection_.y() * scale,
                     selection_.width() * scale, selection_.height() * scale);
    painter.setPen(QPen(QColor("#ffcc66"), 2, Qt::DashLine));
    painter.drawRect(box);
    const auto area = qint64(selection_.width()) * selection_.height();
    const auto label = QString("选区 %1 × %2 = %3 px²")
      .arg(selection_.width()).arg(selection_.height()).arg(area);
    const auto metrics = painter.fontMetrics();
    const double label_width = std::min(target.width(), double(metrics.horizontalAdvance(label) + 10));
    const double label_height = metrics.height() + 4;
    const double x = std::clamp(box.left(), target.left(), target.right() - label_width);
    const double y = std::clamp(box.top() - label_height, target.top(),
                                std::max(target.top(), target.bottom() - label_height));
    const QRectF caption(x, y, label_width, label_height);
    painter.fillRect(caption, QColor("#fff2cf"));
    painter.setPen(QColor("#53390e"));
    painter.drawText(caption, Qt::AlignCenter, metrics.elidedText(label, Qt::ElideRight, int(label_width) - 4));
  }
  void mousePressEvent(QMouseEvent *event) override {
    if (!onSelection || image_.isNull() || !imageRect().contains(event->position())) return;
    if (event->button() == Qt::RightButton) {
      selection_ = {};
      onSelection(selection_);
      update();
    } else if (event->button() == Qt::LeftButton) {
      start_ = imagePoint(event->position());
      dragging_ = true;
    }
  }
  void mouseMoveEvent(QMouseEvent *event) override {
    if (!dragging_ || image_.isNull()) return;
    selection_ = QRect(start_, imagePoint(event->position())).normalized();
    update();
  }
  void mouseReleaseEvent(QMouseEvent *event) override {
    if (!dragging_) return;
    dragging_ = false;
    if (image_.isNull()) return;
    selection_ = QRect(start_, imagePoint(event->position())).normalized();
    onSelection(selection_);
    update();
  }

private:
  QRectF imageRect() const {
    const QSize size = image_.size().scaled(this->size(), Qt::KeepAspectRatio);
    return QRectF((width() - size.width()) / 2., (height() - size.height()) / 2., size.width(), size.height());
  }
  QPoint imagePoint(const QPointF &p) const {
    const auto target = imageRect();
    return {std::clamp(int((p.x() - target.x()) * image_.width() / target.width()), 0, image_.width() - 1),
            std::clamp(int((p.y() - target.y()) * image_.height() / target.height()), 0, image_.height() - 1)};
  }
  QImage image_;
  QString badge_, stage_;
  QPoint start_;
  QRect selection_;
  bool dragging_{false};
};

class SafetyHistogram : public QWidget {
public:
  SafetyHistogram() {
    setMinimumHeight(225);
    setMouseTracking(true);
  }
  void setHsv(const cv::Mat &hsv) {
    for (int i = 0; i < 3; ++i) {
      if (hsv.empty()) {
        bins_[i].release();
        continue;
      }
      const int size = i ? 256 : 180;
      const float range[]{0, static_cast<float>(size)};
      const float *ranges[]{range};
      cv::calcHist(&hsv, 1, &i, {}, bins_[i], 1, &size, ranges);
    }
    update();
  }

protected:
  void paintEvent(QPaintEvent *) override {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    const QColor colors[]{QColor("#8052b9"), QColor("#087969"), QColor("#ab611c")};
    for (int i = 0; i < 3; ++i) {
      const auto plot = plotRect(i);
      const int max_value = i ? 255 : 179;
      const int step = i ? 64 : 45;
      const QFontMetrics metrics(painter.font());
      painter.setPen(QColor("#aab5c0"));
      painter.drawLine(plot.bottomLeft(), plot.bottomRight());
      for (const int value : {0, step, 2 * step, 3 * step, max_value}) {
        const double x = plot.left() + plot.width() * value / max_value;
        painter.setPen(QColor("#aab5c0"));
        painter.drawLine(QPointF(x, plot.bottom()), QPointF(x, plot.bottom() + 4));
        painter.setPen(QColor("#48576a"));
        const auto label = QString::number(value);
        painter.drawText(QPointF(x - metrics.horizontalAdvance(label) / 2., plot.bottom() + 4 + metrics.ascent()), label);
      }
      painter.setPen(colors[i]);
      painter.drawText(QPointF(6, plot.center().y()), QString("HSV").mid(i, 1));
      if (bins_[i].empty()) continue;
      double peak = 0;
      cv::minMaxLoc(bins_[i], nullptr, &peak);
      if (!peak) continue;
      QPainterPath path;
      for (int j = 0; j < bins_[i].rows; ++j) {
        const QPointF p(plot.left() + j * plot.width() / (bins_[i].rows - 1),
                        plot.bottom() - plot.height() * bins_[i].at<float>(j) / peak);
        if (j) path.lineTo(p);
        else path.moveTo(p);
      }
      painter.drawPath(path);
    }
  }

  void mouseMoveEvent(QMouseEvent *event) override {
    for (int i = 0; i < 3; ++i) {
      const auto plot = plotRect(i);
      if (!plot.contains(event->position()) || bins_[i].empty()) continue;
      const int bin = qRound((event->position().x() - plot.x()) / plot.width() * (bins_[i].rows - 1));
      QToolTip::showText(event->globalPosition().toPoint(),
        QString("%1 %2 · %3 像素").arg(QString("HSV").mid(i, 1)).arg(bin).arg(bins_[i].at<float>(bin), 0, 'f', 0), this);
      return;
    }
    QToolTip::hideText();
  }

private:
  QRectF plotRect(int channel) const {
    const double height = this->height() / 3.;
    const int margin = fontMetrics().horizontalAdvance("255") / 2 + 4;
    return QRectF(28, channel * height + 4, width() - 28 - margin, height - fontMetrics().height() - 11);
  }
  std::array<cv::Mat, 3> bins_;
};

SafetyTuning::SafetyTuning(QNetworkAccessManager &http) : http_(http) {
  QSettings saved;
  auto *page = new QVBoxLayout(this);
  auto *source_bar = new QHBoxLayout;
  folder_ = new QPushButton("打开图片文件夹");
  sim_start_ = new QPushButton("启动仿真");
  sim_task_start_ = new QPushButton("运行仿真任务");
  sim_task_reset_ = new QPushButton("复位");
  sim_task_start_->setEnabled(false);
  sim_task_reset_->setEnabled(false);
  sim_overview_ = new QPushButton("3D 全景");
  sim_config_ = new QPushButton("环境配置");
  previous_ = new QPushButton("← A");
  next_ = new QPushButton("D →");
  source_info_ = new QLabel;
  source_info_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  frame_info_ = new QLabel("等待原图");
  source_bar->addWidget(folder_);
  source_bar->addWidget(sim_start_);
  source_bar->addWidget(sim_task_start_);
  source_bar->addWidget(sim_task_reset_);
  source_bar->addWidget(sim_overview_);
  source_bar->addWidget(sim_config_);
  source_bar->addWidget(source_info_, 1);
  source_bar->addWidget(frame_info_);
  source_bar->addWidget(previous_);
  source_bar->addWidget(next_);
  page->addLayout(source_bar);
  auto *layout = new QHBoxLayout;
  page->addLayout(layout, 1);
  grid_ = new QGridLayout;
  const QString titles[]{"原图 · 拖框取样 · 安全区识别", "俯视图 · 全通道与安全区", "紫色安全区掩膜", "红／蓝地面掩膜"};
  for (int i = 0; i < 4; ++i) {
    auto *group = groups_[i] = new QGroupBox(titles[i]);
    auto *box = new QVBoxLayout(group);
    views_[i] = new SafetyFrame;
    box->addWidget(views_[i]);
    grid_->addWidget(group, i / 2, i % 2);
  }
  views_[0]->setFocusPolicy(Qt::ClickFocus);
  layout->addLayout(grid_, 1);
  auto *scroll = new QScrollArea(this);
  controls_page_ = scroll;
  scroll->setObjectName("hsvControls");
  scroll->setWidgetResizable(true);
  auto *side = new QWidget;
  auto *controls = new QVBoxLayout(side);
  hsv_color_ = new QComboBox;
  hsv_color_->addItems({"紫色安全区外框", "红色地面", "蓝色地面"});
  auto *thresholds = new QStackedWidget;
  for (std::size_t color = 0; color < inputs_.size(); ++color) {
    auto *group = new QWidget;
    auto *fields = new QGridLayout(group);
    const auto saved_values = saved.value(QString("hsv/%1").arg(vision_pkg::hsv_names[color])).toList();
    for (int j = 0; j < 3; ++j) fields->addWidget(new QLabel(QString("HSV").mid(j, 1)), 0, j + 1);
    for (int row = 0; row < 2; ++row) fields->addWidget(new QLabel(row ? "最大" : "最小"), row + 1, 0);
    for (std::size_t i = 0; i < inputs_[color].size(); ++i) {
      auto *spin = inputs_[color][i] = new QSpinBox;
      spin->setAlignment(Qt::AlignCenter);
      spin->setRange(0, i % 3 == 0 ? 179 : 255);
      spin->setValue(saved_values.size() == 6 ? saved_values.at(i).toInt() : vision_pkg::hsv_defaults[color][i]);
      spin->setKeyboardTracking(false);
      fields->addWidget(spin, i / 3 + 1, i % 3 + 1);
      connect(spin, &QSpinBox::valueChanged, this, [this, color] {
        if (!vision_pkg::valid_hsv(hsv(color))) {
          status_->setText("S、V 的最小值须小于或等于最大值");
        } else {
          status_->setText(server_.isEmpty() ? "本地阈值已更新" : "本地阈值已更新，可应用到香橙派");
        }
        redraw_.start();
      });
    }
    thresholds->addWidget(group);
  }
  connect(hsv_color_, &QComboBox::currentIndexChanged, thresholds, &QStackedWidget::setCurrentIndex);
  connect(hsv_color_, &QComboBox::currentIndexChanged, this, [this] { showFrame(); });
  controls->addWidget(hsv_color_);
  controls->addWidget(thresholds);
  auto *buttons = new QHBoxLayout;
  read_ = new QPushButton("读取香橙派");
  apply_ = new QPushButton("应用到香橙派");
  buttons->addWidget(read_);
  buttons->addWidget(apply_);
  controls->addLayout(buttons);
  status_ = new QLabel("本地 HSV 阈值");
  status_->setWordWrap(true);
  controls->addWidget(status_);
  auto *histogram = new QGroupBox("HSV 直方图 · 右键取消选区");
  auto *hist_layout = new QVBoxLayout(histogram);
  histogram_ = new SafetyHistogram;
  hist_layout->addWidget(histogram_);
  controls->addWidget(histogram);
  controls->addStretch(1);
  scroll->setWidget(side);
  read_->setEnabled(false);
  apply_->setEnabled(false);
  connect(read_, &QPushButton::clicked, this, [this] { syncHsv(false); });
  connect(apply_, &QPushButton::clicked, this, [this] { syncHsv(true); });
  connect(&poll_, &QTimer::timeout, this, [this] {
    fetchFrame();
    if (!mjpeg_frame_.isEmpty()) {
      QImage frame = QImage::fromData(mjpeg_frame_, "JPEG");
      mjpeg_frame_.clear();
      if (!frame.isNull()) {
        source_info_->setText(source_ == Source::Pi ? "香橙派画面" : "仿真车载画面");
        if (source_ == Source::Sim) {
          sim_start_->setEnabled(false);
          const bool ready = !sim_resetting_ && sim_.state() == QProcess::Running &&
                             sim_task_.state() == QProcess::NotRunning;
          sim_task_start_->setEnabled(ready);
          sim_task_reset_->setEnabled(ready);
        }
        acceptFrame(frame);
      }
    }
  });
  poll_.setInterval(180);
  redraw_.setInterval(25);
  redraw_.setSingleShot(true);
  connect(&redraw_, &QTimer::timeout, this, [this] {
    QSettings saved;
    for (std::size_t i = 0; i < inputs_.size(); ++i) {
      const auto range = hsv(i);
      if (!vision_pkg::valid_hsv(range)) continue;
      QVariantList values;
      for (int value : range) values << value;
      saved.setValue(QString("hsv/%1").arg(vision_pkg::hsv_names[i]), values);
    }
    showFrame();
  });
  connect(folder_, &QPushButton::clicked, this, [this] { openFolder(); });
  connect(sim_start_, &QPushButton::clicked, this, [this] { startSim(); });
  connect(sim_task_start_, &QPushButton::clicked, this, [this] { runSimTask("--start"); });
  connect(sim_task_reset_, &QPushButton::clicked, this, [this] { resetSim(); });
  sim_task_.setProcessChannelMode(QProcess::MergedChannels);
  connect(&sim_task_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus) {
    const auto output = QString::fromUtf8(sim_task_.readAll()).trimmed();
    if (source_ != Source::Sim) return;
    sim_task_reset_->setEnabled(sim_.state() == QProcess::Running);
    source_info_->setToolTip(output);
    if (code || !output.contains("success=True"))
      source_info_->setText("仿真任务请求失败");
  });
  connect(sim_overview_, &QPushButton::clicked, this, [this] { openOverview(); });
  connect(sim_config_, &QPushButton::clicked, this, [this] { showSimConfig(); });
  sim_.setProcessChannelMode(QProcess::MergedChannels);
  connect(&sim_, &QProcess::readyRead, this, [this] {
    sim_error_ = (sim_error_ + QString::fromUtf8(sim_.readAll())).right(4096);
  });
  connect(&sim_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
    if (error != QProcess::FailedToStart) return;
    sim_start_->setEnabled(true);
    source_info_->setToolTip(sim_.errorString());
    source_info_->setText("仿真启动失败");
  });
  connect(&sim_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus status) {
    if (sim_resetting_) {
      sim_resetting_ = false;
      if (code == 0 && status == QProcess::NormalExit) {
        startSim();
        return;
      }
    }
    sim_start_->setEnabled(true);
    sim_task_start_->setEnabled(false);
    sim_task_reset_->setEnabled(false);
    if (source_ != Source::Sim) return;
    source_info_->setToolTip(sim_error_);
    source_info_->setText(code == 0 ? "仿真已退出" : "仿真退出，悬停查看日志");
  });
  connect(previous_, &QPushButton::clicked, this, [this] { browse(-1); });
  connect(next_, &QPushButton::clicked, this, [this] { browse(1); });
  for (auto *scope : {static_cast<QWidget *>(this), controls_page_}) {
    auto *previous_key = new QShortcut(QKeySequence(Qt::Key_A), scope);
    auto *next_key = new QShortcut(QKeySequence(Qt::Key_D), scope);
    previous_key->setContext(Qt::WidgetWithChildrenShortcut);
    next_key->setContext(Qt::WidgetWithChildrenShortcut);
    connect(previous_key, &QShortcut::activated, this, [this] { browse(-1); });
    connect(next_key, &QShortcut::activated, this, [this] { browse(1); });
  }
  setSafetyEnabled(false);
  setSource(Source::Pi);
}

void SafetyTuning::setSafetyEnabled(bool enabled) {
  safety_enabled_ = enabled;
  grid_->removeWidget(groups_[0]);
  grid_->addWidget(groups_[0], 0, 0, 1, enabled ? 1 : 2);
  groups_[0]->setTitle(enabled ? "原图 · 拖框取样 · 安全区识别" : "画面");
  for (std::size_t i = 1; i < groups_.size(); ++i) groups_[i]->setVisible(enabled);
  if (enabled) {
    views_[0]->onSelection = [this](QRect area) {
      selection_ = area;
      showFrame();
    };
  } else {
    views_[0]->clearSelection();
    selection_ = {};
    views_[0]->onSelection = {};
  }
  showFrame();
}

void SafetyTuning::setGroundTeam(const QString &team) {
  if (ground_team_ == team) return;
  ground_team_ = team;
  if (safety_enabled_) showFrame();
}

void SafetyTuning::openFolder() {
  const auto start = QSettings().value("input/folder").toString();
  const auto path = QFileDialog::getExistingDirectory(this, "选择图片文件夹", start);
  if (!path.isEmpty()) loadFolder(path);
}

void SafetyTuning::loadFolder(const QString &path) {
  if (path.isEmpty()) return;
  const auto formats = QImageReader::supportedImageFormats();
  QStringList files;
  for (const auto &entry : QDir(path).entryInfoList(QDir::Files | QDir::Readable, QDir::Name | QDir::IgnoreCase))
    if (formats.contains(entry.suffix().toLatin1().toLower())) files.append(entry.absoluteFilePath());
  if (files.isEmpty()) {
    source_info_->setText("文件夹里没有图片");
    return;
  }
  files_ = files;
  file_index_ = 0;
  QSettings().setValue("input/folder", path);
  updateFrameSource();
  browse(0);
}

void SafetyTuning::browse(int step) {
  if (source_ != Source::Folder || files_.isEmpty()) return;
  const auto count = files_.size();
  file_index_ = (file_index_ + step + count) % count;
  const auto &path = files_.at(file_index_);
  QImageReader reader(path);
  reader.setAutoTransform(true);
  const auto image = reader.read();
  selection_ = {};
  views_[0]->clearSelection();
  const auto name = QFileInfo(path).fileName();
  source_info_->setText(QString("%1 / %2 · %3%4").arg(file_index_ + 1).arg(count)
    .arg(name, image.isNull() ? " · 读取失败" : ""));
  source_info_->setToolTip(path);
  acceptFrame(image);
}

void SafetyTuning::setSource(Source source) {
  source_ = source;
  poll_.stop();
  auto *reply = frame_reply_.data();
  frame_reply_.clear();
  if (reply) reply->abort();
  stopMjpeg();
  sim_task_start_->setEnabled(false);
  sim_task_reset_->setEnabled(source == Source::Sim && !sim_resetting_ &&
                             sim_.state() == QProcess::Running);
  files_.clear();
  frame_tag_.clear();
  legacy_video_ = false;
  source_info_->setToolTip({});
  folder_->setVisible(source == Source::Folder);
  previous_->setVisible(source == Source::Folder);
  next_->setVisible(source == Source::Folder);
  for (auto *button : {sim_start_, sim_task_start_, sim_task_reset_, sim_overview_, sim_config_})
    button->setVisible(source == Source::Sim);
  acceptFrame({});
  updateFrameSource();
  if (source == Source::Folder) {
    source_info_->setText("请选择图片文件夹");
    loadFolder(QSettings().value("input/folder").toString());
  } else if (source == Source::Sim) {
    source_info_->setText(sim_resetting_ ? "正在复位场景" : "等待仿真画面");
    if (!sim_resetting_) {
      if (sim_.state() == QProcess::NotRunning) startMjpeg(sim_url_.resolved(QUrl("video")));
      else poll_.start();
    }
  } else {
    source_info_->setText(server_.isEmpty() ? "等待香橙派连接" : "等待香橙派画面");
  }
}

SafetyTuning::~SafetyTuning() {
  sim_resetting_ = false;
  if (sim_task_.state() != QProcess::NotRunning) sim_task_.kill();
  if (sim_.state() != QProcess::NotRunning) {
    sim_.closeWriteChannel();
    // 仿真没在 12 秒内退出就强制结束，避免关闭客户端后还留着 Python 进程。
    if (!sim_.waitForFinished(12000)) sim_.kill();
  }
}

void SafetyTuning::startSim() {
  QDir dir(QCoreApplication::applicationDirPath());
  while (!dir.exists("tools/sim/stream.py") && dir.cdUp()) {}
  auto python = qEnvironmentVariable("GC_SIM_PY");
  if (python.isEmpty()) {
    // 与原电脑仿真入口共用已安装依赖的 Python。
    python = "D:/MySoftware/miniconda3/envs/yolov8/python.exe";
    if (!QFileInfo::exists(python)) python = QStandardPaths::findExecutable("python");
  }
  if (!dir.exists("tools/sim/stream.py") || python.isEmpty()) {
    source_info_->setText("启动仿真需要工程目录和 Python");
    return;
  }
  if (sim_.state() != QProcess::NotRunning) return;
  QTcpServer streamSocket, controlSocket, rosSocket;
  if (!streamSocket.listen(QHostAddress::LocalHost, 0) ||
      !controlSocket.listen(QHostAddress::LocalHost, 0) ||
      !rosSocket.listen(QHostAddress::LocalHost, 0)) {
    source_info_->setText("无法分配仿真空闲端口");
    return;
  }
  const int streamPort = streamSocket.serverPort();
  const int controlPort = controlSocket.serverPort();
  const int rosPort = rosSocket.serverPort();
  streamSocket.close();
  controlSocket.close();
  rosSocket.close();
  sim_url_ = QUrl(QString("http://127.0.0.1:%1/").arg(streamPort));
  sim_ros_server_ = QUrl(QString("http://127.0.0.1:%1/").arg(rosPort));
  sim_error_.clear();
  sim_start_->setEnabled(false);
  sim_.setWorkingDirectory(dir.absolutePath());
  sim_.start(python, {
    "-X", "utf8", dir.absoluteFilePath("tools/sim/stream.py"), "--client", "--ros",
    "--port", QString::number(streamPort),
    "--control-port", QString::number(controlPort),
    "--ros-port", QString::number(rosPort),
  });
  if (source_ == Source::Sim) {
    source_info_->setToolTip({});
    source_info_->setText("正在启动仿真");
    stopMjpeg();
    frame_tag_.clear();
    poll_.start();
  }
}

void SafetyTuning::resetSim() {
  if (sim_resetting_ || sim_.state() != QProcess::Running || sim_task_.state() != QProcess::NotRunning)
    return;
  sim_resetting_ = true;
  sim_task_start_->setEnabled(false);
  sim_task_reset_->setEnabled(false);
  auto *reply = frame_reply_.data();
  frame_reply_.clear();
  if (reply) reply->abort();
  stopMjpeg();
  acceptFrame({});
  source_info_->setText("正在复位场景");
  // 先让旧场景和 ROS 正常退出，finished 回调再加载初始场景。
  sim_.closeWriteChannel();
}

void SafetyTuning::openOverview() {
  QNetworkRequest request(sim_url_.resolved(QUrl("overview")));
  request.setTransferTimeout(2500);
  request.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
  auto *reply = http_.post(request, QByteArray());
  connect(reply, &QNetworkReply::finished, this, [this, reply] {
    if (reply->error() != QNetworkReply::NoError && source_ == Source::Sim)
      source_info_->setText("全景尚未就绪");
    reply->deleteLater();
  });
}

void SafetyTuning::runSimTask(const QString &action) {
  if (sim_.state() != QProcess::Running || sim_task_.state() != QProcess::NotRunning) return;
  sim_task_start_->setEnabled(false);
  sim_task_reset_->setEnabled(false);
  sim_task_.setWorkingDirectory(sim_.workingDirectory());
  sim_task_.start("wsl.exe", {"-d", "Ubuntu-22.04", "--", "bash", "tools/sim/run_sim.sh", action});
}

void SafetyTuning::showSimConfig() {
  QNetworkRequest request(sim_url_.resolved(QUrl("config")));
  request.setTransferTimeout(2500);
  auto *reply = http_.get(request);
  connect(reply, &QNetworkReply::finished, this, [this, reply] {
    const auto config = QJsonDocument::fromJson(reply->readAll());
    reply->deleteLater();
    if (source_ != Source::Sim) return;
    if (!config.isObject()) {
      source_info_->setText("请先启动仿真，再查看环境配置");
      return;
    }
    auto *dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle("仿真环境配置");
    auto *layout = new QVBoxLayout(dialog);
    auto *text = new QPlainTextEdit(QString::fromUtf8(config.toJson()));
    text->setReadOnly(true);
    layout->addWidget(text);
    dialog->resize(720, 560);
    dialog->show();
  });
}

void SafetyTuning::stopMjpeg() {
  auto *prior = mjpeg_reply_.data();
  mjpeg_reply_.clear();
  if (prior) prior->abort();
  mjpeg_buffer_.clear();
  mjpeg_frame_.clear();
}

void SafetyTuning::startMjpeg(const QUrl &url) {
  stopMjpeg();
  QNetworkRequest request(url);
  request.setTransferTimeout(5000);
  auto *reply = http_.get(request);
  mjpeg_reply_ = reply;
  connect(reply, &QNetworkReply::readyRead, this, [this, reply] {
    if (mjpeg_reply_ != reply) return;
    mjpeg_buffer_ += reply->readAll();
    const QByteArray soi("\xff\xd8", 2), eoi("\xff\xd9", 2);
    while (true) {
      const auto start = mjpeg_buffer_.indexOf(soi);
      if (start < 0) {
        mjpeg_buffer_ = mjpeg_buffer_.right(1);
        break;
      }
      if (start) mjpeg_buffer_.remove(0, start);
      const auto end = mjpeg_buffer_.indexOf(eoi, 2);
      if (end < 0) break;
      mjpeg_frame_ = mjpeg_buffer_.left(end + 2);
      mjpeg_buffer_.remove(0, end + 2);
    }
    if (mjpeg_buffer_.size() > 8 * 1024 * 1024) mjpeg_buffer_.clear();
  });
  connect(reply, &QNetworkReply::finished, this, [this, reply, url] {
    reply->deleteLater();
    if (mjpeg_reply_ != reply) return;
    mjpeg_reply_.clear();
    if (source_ == Source::Pi) {
      source_info_->setText("等待香橙派画面");
      QTimer::singleShot(1000, this, [this, url] {
        if (source_ == Source::Pi && legacy_video_ && !mjpeg_reply_ &&
            server_.resolved(QUrl("/video")) == url)
          startMjpeg(url);
      });
      return;
    }
    acceptFrame({});
    sim_task_start_->setEnabled(false);
    if (sim_.state() == QProcess::NotRunning) {
      sim_start_->setEnabled(true);
      if (sim_error_.isEmpty()) source_info_->setText("等待仿真，可点击启动仿真");
    }
    QTimer::singleShot(1000, this, [this] {
      if (source_ == Source::Sim && !sim_resetting_ && !mjpeg_reply_)
        startMjpeg(sim_url_.resolved(QUrl("video")));
    });
  });
  poll_.start();
}

void SafetyTuning::updateFrameSource() {
  previous_->setEnabled(files_.size() > 1);
  next_->setEnabled(files_.size() > 1);
  apply_->setEnabled(!server_.isEmpty() && !hsv_reply_);
  if (source_ == Source::Pi && !server_.isEmpty()) {
    poll_.start();
    fetchFrame();
  }
}

void SafetyTuning::setServer(const QUrl &server, bool delivery_preview) {
  if (server_ == server && delivery_preview_ == delivery_preview) return;
  if (server_ == server) {
    delivery_preview_ = delivery_preview;
    updateDeliveryPlan(false);
    return;
  }
  delivery_preview_ = delivery_preview;
  updateDeliveryPlan(false);
  server_ = server;
  ground_team_.clear();
  frame_tag_.clear();
  for (auto *slot : {&frame_reply_, &hsv_reply_}) {
    auto *reply = slot->data();
    slot->clear();
    if (reply) reply->abort();
  }
  if (source_ == Source::Pi) {
    poll_.stop();
    stopMjpeg();
    legacy_video_ = false;
    acceptFrame({});
    source_info_->setText(server_.isEmpty() ? "等待香橙派连接" : "等待香橙派画面");
  }
  read_->setEnabled(!server_.isEmpty());
  apply_->setEnabled(!server_.isEmpty());
  status_->setText(server_.isEmpty() ? "本地 HSV 阈值" : "本地阈值可读取或应用到香橙派");
  if (!server_.isEmpty() && source_ == Source::Pi) syncHsv(false);
  updateFrameSource();
}

void SafetyTuning::fetchFrame() {
  const bool sim = source_ == Source::Sim;
  if (frame_reply_ || legacy_video_) return;
  if (sim ? (sim_resetting_ || sim_.state() != QProcess::Running)
          : (source_ != Source::Pi || server_.isEmpty())) return;
  const auto server = sim ? sim_ros_server_ : server_;
  QNetworkRequest request(server.resolved(QUrl("/safety/frame?format=jpeg")));
  request.setTransferTimeout(3000);
  if (!frame_tag_.isEmpty()) request.setRawHeader("If-None-Match", frame_tag_);
  auto *reply = http_.get(request);
  frame_reply_ = reply;
  connect(reply, &QNetworkReply::finished, this, [this, reply, sim, server] {
    reply->deleteLater();
    if (frame_reply_ != reply) return;
    frame_reply_.clear();
    const auto overlays = QJsonDocument::fromJson(reply->rawHeader("X-Gongchuang-Vision")).object();
    const auto code = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    if (code == 404) {
      legacy_video_ = true;
      startMjpeg(server.resolved(QUrl("/video")));
      return;
    }
    if (code == 304) {
      if (overlays_ != overlays) {
        overlays_ = overlays;
        showFrame();
      }
      return;
    }
    QImage next;
    if (reply->error() != QNetworkReply::NoError || !next.loadFromData(reply->readAll())) {
      frame_tag_.clear();
      if (image_.isNull()) {
        source_info_->setText(sim ? "等待仿真画面" : "等待香橙派画面");
      } else {
        source_info_->setText("画面暂未更新 · 显示上一帧");
      }
      return;
    } else {
      frame_tag_ = reply->rawHeader("ETag");
      source_info_->setText(sim ? "仿真车载画面" : "香橙派画面");
      if (sim) {
        const bool ready = !sim_resetting_ && sim_task_.state() == QProcess::NotRunning;
        sim_task_start_->setEnabled(ready);
        sim_task_reset_->setEnabled(ready);
      }
    }
    acceptFrame(next, overlays);
  });
}

void SafetyTuning::acceptFrame(QImage image, const QJsonObject &overlays) {
  if (image_.size() != image.size()) selection_ = {};
  image_ = image.convertToFormat(QImage::Format_BGR888);
  overlays_ = overlays;
  showFrame();
}

void SafetyTuning::updateDeliveryPlan(bool active) {
  if (!active) {
    delivery_plan_ = {};
    auto *reply = plan_reply_.data();
    plan_reply_.clear();
    if (reply) reply->abort();
    return;
  }
  if (plan_reply_ || !delivery_plan_.isNull()) return;
  QNetworkRequest request(server_.resolved(QUrl("/safety/plan")));
  request.setTransferTimeout(1000);
  auto *reply = http_.get(request);
  plan_reply_ = reply;
  connect(reply, &QNetworkReply::finished, this, [this, reply] {
    reply->deleteLater();
    if (plan_reply_ != reply) return;
    plan_reply_.clear();
    if (reply->error() == QNetworkReply::NoError && delivery_plan_.loadFromData(reply->readAll()))
      showFrame();
  });
}

vision_pkg::HsvRange SafetyTuning::hsv(std::size_t color) const {
  vision_pkg::HsvRange result{};
  for (std::size_t i = 0; i < result.size(); ++i) result[i] = inputs_[color][i]->value();
  return result;
}

void SafetyTuning::syncHsv(bool save) {
  if (server_.isEmpty() || hsv_reply_) return;
  QNetworkRequest request(server_.resolved(QUrl("/safety/hsv")));
  request.setTransferTimeout(3000);
  const std::array ranges{hsv(0), hsv(1), hsv(2)};
  if (save) {
    QUrlQuery fields;
    for (std::size_t i = 0; i < ranges.size(); ++i) {
      if (!vision_pkg::valid_hsv(ranges[i])) {
        status_->setText("S、V 的最小值须小于或等于最大值");
        return;
      }
      QStringList values;
      for (const auto value : ranges[i]) values << QString::number(value);
      fields.addQueryItem(vision_pkg::hsv_names[i], values.join(','));
    }
    request.setRawHeader("X-Gongchuang-Client", "qt");
    request.setHeader(QNetworkRequest::ContentTypeHeader, "application/x-www-form-urlencoded");
    hsv_reply_ = http_.post(request, fields.toString(QUrl::FullyEncoded).toUtf8());
  } else {
    hsv_reply_ = http_.get(request);
  }
  auto *reply = hsv_reply_.data();
  read_->setEnabled(false);
  apply_->setEnabled(false);
  status_->setText(save ? "正在应用到香橙派…" : "正在读取香橙派阈值…");
  connect(reply, &QNetworkReply::finished, this, [this, reply, save, ranges] {
    reply->deleteLater();
    if (hsv_reply_ != reply) return;
    hsv_reply_.clear();
    const auto object = QJsonDocument::fromJson(reply->readAll()).object();
    const bool synced = reply->error() == QNetworkReply::NoError && object.value("purple").toArray().size() == 6;
    if (synced) {
      bool full = true, edited = false;
      for (std::size_t i = 0; i < ranges.size(); ++i) {
        const auto values = object.value(vision_pkg::hsv_names[i]).toArray();
        full = full && values.size() == 6;
        if (hsv(i) != ranges[i]) {
          edited = true;
          continue;
        }
        if (values.size() != 6) continue;
        for (std::size_t j = 0; j < inputs_[i].size(); ++j) {
          QSignalBlocker block(inputs_[i][j]);
          inputs_[i][j]->setValue(values.at(j).toInt());
        }
      }
      QString message = save ? "香橙派阈值已生效" : "已读取香橙派阈值";
      if (!full) message = "香橙派只支持同步紫色阈值";
      if (edited) message += "，已保留本地新修改";
      status_->setText(message);
      redraw_.start();
    } else {
      status_->setText(save ? "应用失败，重新读取香橙派阈值后可重试" : "无法读取，请确认安全区节点已启动");
    }
    read_->setEnabled(true);
    apply_->setEnabled(true);
  });
}

namespace {

struct TopDownCalib {
  double w{1280.0}, h{720.0}, fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  double fwd{0.122}, right{0.0}, z{0.149}, pitch_off{0.0};
  double tilt_radius_m{0.0};
  double k1{0.0}, k2{0.0}, p1{0.0}, p2{0.0}, k3{0.0};
};

TopDownCalib parse_calib(const QJsonObject &obj) {
  TopDownCalib c;
  if (obj.isEmpty()) return c;
  c.w = obj.value("w").toDouble(1280.0);
  c.h = obj.value("h").toDouble(720.0);
  c.fx = obj.value("fx").toDouble(0.0);
  c.fy = obj.value("fy").toDouble(0.0);
  c.cx = obj.value("cx").toDouble(0.0);
  c.cy = obj.value("cy").toDouble(0.0);
  c.fwd = obj.value("fwd").toDouble(0.122);
  c.right = obj.value("right").toDouble(0.0);
  c.z = obj.value("z").toDouble(0.149);
  c.pitch_off = obj.value("pitch_off").toDouble(0.0);
  c.tilt_radius_m = obj.value("tilt_radius_m").toDouble(0.0);
  const auto dist = obj.value("dist").toArray();
  if (dist.size() >= 1) c.k1 = dist[0].toDouble();
  if (dist.size() >= 2) c.k2 = dist[1].toDouble();
  if (dist.size() >= 3) c.p1 = dist[2].toDouble();
  if (dist.size() >= 4) c.p2 = dist[3].toDouble();
  if (dist.size() >= 5) c.k3 = dist[4].toDouble();
  return c;
}

cv::Point2d camera_ray(double px, double py, int w, int h, const TopDownCalib &c) {
  constexpr double kPi = 3.14159265358979323846;
  const bool cal = c.fx > 0.0 && c.fy > 0.0 && c.w > 0.0 && c.h > 0.0;
  double fx, fy, cx, cy;
  if (cal) {
    const double sx = double(w) / c.w, sy = double(h) / c.h;
    fx = c.fx * sx;
    fy = c.fy * sy;
    cx = c.cx > 0.0 ? c.cx * sx : w * 0.5;
    cy = c.cy > 0.0 ? c.cy * sy : h * 0.5;
  } else {
    fx = fy = w / (2.0 * std::tan(70.0 * kPi / 360.0));
    cx = w * 0.5;
    cy = h * 0.5;
  }
  const double x0 = (px - cx) / fx, y0 = (py - cy) / fy;
  double u = x0, v = y0;
  if (cal && (std::abs(c.k1) > 1e-9 || std::abs(c.k2) > 1e-9 || std::abs(c.p1) > 1e-9 ||
              std::abs(c.p2) > 1e-9 || std::abs(c.k3) > 1e-9)) {
    for (int it = 0; it < 5; ++it) {
      const double r2 = u * u + v * v;
      const double ic = 1.0 / std::max(0.2, 1.0 + ((c.k3 * r2 + c.k2) * r2 + c.k1) * r2);
      const double dx = 2.0 * c.p1 * u * v + c.p2 * (r2 + 2.0 * u * u);
      const double dy = c.p1 * (r2 + 2.0 * v * v) + 2.0 * c.p2 * u * v;
      u = (x0 - dx) * ic;
      v = (y0 - dy) * ic;
    }
  }
  return {u, v};
}

bool ground_project(cv::Point2d ray, double pitch_deg, const TopDownCalib &c, cv::Point2d &ground) {
  constexpr double kPi = 3.14159265358979323846;
  const double a = (pitch_deg + c.pitch_off) * kPi / 180.0;
  const double sin_a = std::sin(a), cos_a = std::cos(a);
  const double camera_forward = c.fwd + c.tilt_radius_m * (cos_a - 1.0);
  const double camera_height = c.z - c.tilt_radius_m * sin_a;
  const double down = sin_a + ray.y * cos_a;
  if (down <= 0.02) return false;
  const double scale = camera_height / down;
  ground = {camera_forward + scale * (cos_a - ray.y * sin_a), c.right + scale * ray.x};
  return ground.x > 0.05;
}

std::vector<cv::Point> approx_zone_quad(const std::vector<cv::Point> &polygon) {
  std::vector<cv::Point> quad;
  const double perimeter = cv::arcLength(polygon, true);
  for (double e : {.005, .008, .012, .018, .025, .035}) {
    cv::approxPolyDP(polygon, quad, e * perimeter, true);
    if (quad.size() == 4) break;
  }
  return quad.size() == 4 && cv::isContourConvex(quad) ? quad : std::vector<cv::Point>{};
}

std::vector<cv::Point> fit_preview_quad(const std::vector<cv::Point> &polygon) {
  if (polygon.size() < 4) return {};
  std::vector<cv::Point> hull;
  cv::convexHull(polygon, hull);
  if (hull.size() <= 4) return hull.size() == 4 ? hull : std::vector<cv::Point>{};
  auto quad = approx_zone_quad(hull);
  if (!quad.empty()) return quad;

  // 简化可能直接跨过四点，逐次删掉与相邻两点形成面积最小的顶点。
  while (hull.size() > 4) {
    const auto area = [&](std::size_t i) {
      const auto &prev = hull[(i + hull.size() - 1) % hull.size()];
      const auto &next = hull[(i + 1) % hull.size()];
      return std::abs((hull[i] - prev).cross(next - hull[i]));
    };
    std::size_t remove = 0;
    for (std::size_t i = 1; i < hull.size(); ++i)
      if (area(i) < area(remove)) remove = i;
    hull.erase(hull.begin() + remove);
  }
  return hull;
}

// 用较近的安全区长边估计俯角。后侧围栏有高度，只用于排除不合理的形状。
struct ZonePitchFit {
  double pitch;
  std::array<cv::Point2d, 4> corners;
};

std::optional<ZonePitchFit> fit_zone_pitch(const std::vector<cv::Point> &polygon, int w, int h,
                                          const TopDownCalib &calib, double nominal, double limit, double long_m) {
  if (polygon.size() < 4 || !(long_m > 0)) return {};
  const auto bounds = cv::boundingRect(polygon);
  if (bounds.x < 4 || bounds.y < 4 || bounds.br().x > w - 4 || bounds.br().y > h - 4) return {};
  const auto quad = approx_zone_quad(polygon);
  if (quad.empty()) return {};
  std::array<double, 4> lengths;
  std::array<cv::Point2d, 4> rays;
  for (int i = 0; i < 4; ++i) {
    lengths[i] = cv::norm(quad[i] - quad[(i + 1) % 4]);
    rays[i] = camera_ray(quad[i].x, quad[i].y, w, h, calib);
  }
  const auto fit_pair = [&](int near) -> std::optional<ZonePitchFit> {
    if (quad[near].y + quad[near + 1].y < quad[near + 2].y + quad[(near + 3) % 4].y)
      near += 2;
    const int end = (near + 1) % 4, far = (near + 2) % 4, far_end = (near + 3) % 4;
    if (std::abs(quad[near].x - quad[end].x) < .045 * w) return {};

    const double min_pitch = nominal - limit;
    const double max_pitch = nominal + limit;
    double best_error = .035;
    std::optional<ZonePitchFit> best;
    for (double pitch = min_pitch; pitch <= max_pitch; pitch += .10) {
      cv::Point2d a, b, c, d;
      if (!ground_project(rays[near], pitch, calib, a) || !ground_project(rays[end], pitch, calib, b)) continue;
      const auto edge = b - a;
      const double length = cv::norm(edge);
      const double error = std::abs(length - long_m);
      if (error >= best_error ||
          !ground_project(rays[far], pitch, calib, c) || !ground_project(rays[far_end], pitch, calib, d)) continue;
      const double far_length = cv::norm(d - c);
      if (length + far_length <= cv::norm(c - b) + cv::norm(d - a)) continue;
      const auto span = (c + d - a - b) * .5;
      const double depth = std::abs(edge.cross(span)) / length;
      if (far_length < .38 || far_length > 1.10 || depth < .16 || depth > .80) continue;
      if ((c + d).x <= (a + b).x || std::max(cv::norm(a), cv::norm(b)) > 5.6) continue;
      const auto middle = (a + b) * .5;
      const auto half_edge = edge * (.5 * long_m / length);
      cv::Point2d normal(-edge.y / length, edge.x / length);
      if (normal.dot(span) < 0) normal *= -1;
      const auto depth_edge = normal * .36;
      best = ZonePitchFit{pitch, {middle - half_edge, middle + half_edge,
                                 middle + half_edge + depth_edge, middle - half_edge + depth_edge}};
      best_error = error;
    }
    return best;
  };
  const double pair0 = lengths[0] + lengths[2], pair1 = lengths[1] + lengths[3];
  if (std::min(pair0, pair1) * 1.25 <= std::max(pair0, pair1))
    return fit_pair(pair0 > pair1 ? 0 : 1);
  const auto fit0 = fit_pair(0), fit1 = fit_pair(1);
  if (fit0 && fit1) return {};
  return fit0 ? fit0 : fit1;
}

double block_radius(const QString &name) {
  return name == "orange" ? 0.025 : 0.02;
}

bool same_box(const QJsonArray &a, const QJsonArray &b) {
  if (a.size() != 5 || b.size() != 5 || a[0].toString() != b[0].toString()) return false;
  for (int i = 1; i < 5; ++i)
    if (std::abs(a[i].toDouble() - b[i].toDouble()) > 2.0) return false;
  return true;
}

}  // namespace

void SafetyTuning::showFrame() {
  const bool plan_active = delivery_preview_ && source_ == Source::Pi && !image_.isNull() &&
    overlays_.value("stage").toString() == "align_zone/plan_preview";
  updateDeliveryPlan(plan_active);
  if (image_.isNull()) {
    for (auto *view : views_) view->setImage({});
    histogram_->setHsv({});
    frame_info_->setText("等待原图");
    return;
  }
  const cv::Mat bgr(image_.height(), image_.width(), CV_8UC3, image_.bits(), image_.bytesPerLine());
  const int thickness = std::max(2, bgr.cols / 480);
  const double font_size = std::max(.45, bgr.cols / 1800.);
  const auto draw_box = [&](cv::Mat &canvas, const QJsonArray &box, const QJsonValue &confidence, bool target) {
    if (box.size() != 5) return;
    const cv::Point upper(qRound(std::clamp(box[1].toDouble(), 0., double(canvas.cols - 1))),
                          qRound(std::clamp(box[2].toDouble(), 0., double(canvas.rows - 1))));
    const cv::Point lower(qRound(std::clamp(box[3].toDouble(), 0., double(canvas.cols - 1))),
                          qRound(std::clamp(box[4].toDouble(), 0., double(canvas.rows - 1))));
    if (lower.x <= upper.x || lower.y <= upper.y) return;
    const auto name = box[0].toString();
    cv::Scalar color(155, 120, 115);
    if (name == "green") color = {40, 185, 35};
    else if (name == "orange") color = {0, 125, 255};
    else if (name == "blue") color = {255, 135, 35};
    else if (name == "black") color = {25, 25, 25};
    if (target) color = {0, 220, 255};
    cv::rectangle(canvas, upper, lower, color, thickness);
    auto label = (target ? "target " + name : name).toStdString();
    const double score = confidence.toDouble(-1.0);
    if (score >= 0.0 && score <= 1.0) label += cv::format(" %.1f%%", score * 100.0);
    int baseline = 0;
    const auto bounds = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, font_size, thickness, &baseline);
    const auto x = std::min(upper.x, std::max(0, canvas.cols - bounds.width));
    cv::putText(canvas, label, {x, std::max(18, upper.y - 4)}, cv::FONT_HERSHEY_SIMPLEX,
                font_size, color, thickness, cv::LINE_AA);
  };
  const auto boxes = overlays_.value("boxes").toArray();
  const auto box_scores = overlays_.value("box_scores").toArray();
  const auto selected_box = overlays_.value("target").toArray();
  const auto draw_reference = [&](cv::Mat &canvas) {
    const auto point = overlays_.value("point").toArray();
    const cv::Point pixel = point.size() == 2 ? cv::Point(qRound(point[0].toDouble()), qRound(point[1].toDouble()))
                                            : cv::Point(canvas.cols / 2, qRound(canvas.rows * (630. / 720.)));
    if (!cv::Rect(0, 0, canvas.cols, canvas.rows).contains(pixel)) return;
    const int size = std::max(18, qRound(canvas.cols * .034));
    const int stroke = std::max(2, qRound(canvas.cols * .003));
    cv::drawMarker(canvas, pixel, {15, 15, 15}, cv::MARKER_CROSS, size, stroke + 2, cv::LINE_AA);
    cv::drawMarker(canvas, pixel, {70, 255, 30}, cv::MARKER_CROSS, size, stroke, cv::LINE_AA);
  };

  bool hsv_valid = false;
  vision_pkg::SafetyDebug debug;
  vision_pkg::Safety result;
  const int mask_color = hsv_color_->currentIndex();
  const auto ground_roi = detector_.ground_roi(bgr.size());
  if (safety_enabled_) {
    const QRect sample = selection_.isEmpty()
      ? (mask_color == 0 ? image_.rect() : QRect(ground_roi.x, ground_roi.y, ground_roi.width, ground_roi.height))
      : selection_.intersected(image_.rect());
    cv::Mat hsv_image;
    cv::cvtColor(bgr(cv::Rect(sample.x(), sample.y(), sample.width(), sample.height())), hsv_image, cv::COLOR_BGR2HSV);
    histogram_->setHsv(hsv_image);
    const auto range = hsv(0);
    hsv_valid = vision_pkg::valid_hsv(range);
    if (hsv_valid) {
      result = detector_.detect(bgr, range, &debug);
    }
  }

  const auto draw_verify_guide = [&](cv::Mat &canvas) {
    const int verify_min_y = overlays_.value("verify_min_y").toInt(200);
    const double cam_angle = overlays_.contains("cam_angle") ? overlays_.value("cam_angle").toDouble(-1.0) : -1.0;
    const auto st = overlays_.value("stage").toString();
    const bool show_verify = (st == "grab/verify") || (st == "grab_closed") || (st == "identify_load") || (cam_angle >= 60.0);
    if (!show_verify || verify_min_y < 0 || verify_min_y >= canvas.rows) return;
    const auto point = overlays_.value("point").toArray();
    const double point_x = point.size() == 2 ? point[0].toDouble() : (canvas.cols / 2.0);
    const int cx = qRound(point_x + overlays_.value("verify_x_offset").toInt());
    const int half_top = qRound(overlays_.value("verify_half_top_ratio").toDouble(0.11) * canvas.cols);
    const int half_bot = qRound(overlays_.value("verify_half_bottom_ratio").toDouble(0.24) * canvas.cols);
    const int y_knee = verify_min_y + qRound((0.13 * canvas.cols) / 0.42);
    cv::line(canvas, {0, verify_min_y}, {canvas.cols - 1, verify_min_y}, {255, 80, 255}, thickness, cv::LINE_AA);
    cv::line(canvas, {cx - half_top, verify_min_y}, {cx - half_bot, y_knee}, {255, 220, 40}, thickness, cv::LINE_AA);
    cv::line(canvas, {cx + half_top, verify_min_y}, {cx + half_bot, y_knee}, {255, 220, 40}, thickness, cv::LINE_AA);
    if (y_knee < canvas.rows - 1) {
      cv::line(canvas, {cx - half_bot, y_knee}, {cx - half_bot, canvas.rows - 1}, {255, 220, 40}, thickness, cv::LINE_AA);
      cv::line(canvas, {cx + half_bot, y_knee}, {cx + half_bot, canvas.rows - 1}, {255, 220, 40}, thickness, cv::LINE_AA);
    }
    cv::putText(canvas, "verify_min_y: " + std::to_string(verify_min_y),
                {10, std::max(18, verify_min_y - 6)}, cv::FONT_HERSHEY_SIMPLEX, font_size, {255, 80, 255}, thickness, cv::LINE_AA);
  };

  // [0] 第一行第一列：原图、识别结果和投放对准规划。
  QImage preview = image_;
  const auto track = overlays_.value("track_error").toObject();
  const bool has_track_target = track.contains("dx_px");
  const bool within_tolerance = track.value("within_tolerance").toBool();
  const auto simple_poly = result.status.ok ? fit_preview_quad(result.polygon) : std::vector<cv::Point>{};
  const auto stage = overlays_.value("stage").toString();
  {
    cv::Mat marked(preview.height(), preview.width(), CV_8UC3, preview.bits(), preview.bytesPerLine());
    for (qsizetype i = 0; i < boxes.size(); ++i) {
      const auto box = boxes[i].toArray();
      if (!same_box(box, selected_box)) draw_box(marked, box, box_scores.at(i), false);
    }
    draw_box(marked, selected_box, overlays_.value("target_score"), true);
    draw_verify_guide(marked);
    if (result.status.detected) {
      const cv::Scalar contour = result.status.full ? cv::Scalar(0, 220, 255) : cv::Scalar(0, 130, 255);
      cv::polylines(marked, result.polygon, true, contour, thickness, cv::LINE_AA);
      if (simple_poly.size() == 4) {
        const cv::Scalar cyan(255, 220, 0);
        cv::polylines(marked, simple_poly, true, cyan, thickness, cv::LINE_AA);
        for (const auto &pt : simple_poly) cv::circle(marked, pt, thickness + 2, cyan, -1, cv::LINE_AA);
      }
    }
    if (has_track_target) {
      const int dx = static_cast<int>(track.value("dx_px").toDouble());
      const int dy = static_cast<int>(track.value("dy_px").toDouble());
      const auto text = cv::format("(%+d, %+d) px", dx, dy);
      const cv::Point origin(10, std::max(24, marked.rows / 12));
      const cv::Scalar color = within_tolerance ? cv::Scalar{80, 255, 80} : cv::Scalar{30, 210, 250};
      cv::putText(marked, text, origin, cv::FONT_HERSHEY_SIMPLEX, font_size, {0, 0, 0}, thickness + 2, cv::LINE_AA);
      cv::putText(marked, text, origin, cv::FONT_HERSHEY_SIMPLEX, font_size, color, thickness, cv::LINE_AA);
    }
    draw_reference(marked);
  }
  const auto title = stage.isEmpty() ? QString("waiting") : QString(stage).replace("/", " / ");
  QString safety_info;
  if (!delivery_plan_.isNull()) {
    views_[0]->setImage(delivery_plan_, {}, title);
    safety_info = "投放对准规划";
  } else {
    views_[0]->setImage(preview, {}, title);
    if (safety_enabled_ && hsv_valid) {
      if (result.status.detected) {
        safety_info = QString("%1 px² · %2 · ok=%3").arg(std::llround(debug.area))
          .arg(QString::fromStdString(result.flag)).arg(result.status.ok ? "True" : "False");
      } else {
        safety_info = debug.area > 0.0 ? QString("未检出 (%1 px²)").arg(std::llround(debug.area)) : "未检出";
      }
    }
  }
  QString frame_info;
  if (track.isEmpty()) {
    frame_info = QString("%1 × %2").arg(image_.width()).arg(image_.height());
  } else {
    const int old_limit = track.value("tolerance_px").toInt();
    const auto state = has_track_target ? (within_tolerance ? "已对齐" : "未对齐") : "未看到目标";
    frame_info = QString("阈值 (%1, %2) px  ·  %3")
      .arg(track.value("dx_thres").toInt(old_limit)).arg(track.value("dy_thres").toInt(old_limit)).arg(state);
  }
  if (!safety_info.isEmpty()) frame_info += "  ·  " + safety_info;
  frame_info_->setText(frame_info);
  if (!safety_enabled_) return;

  // [1] 第一行第二列：圆形极坐标俯视图（全部物块通道 + 投影安全区）
  const bool has_topdown = safety_enabled_ || !boxes.isEmpty();
  if (!has_topdown) {
    views_[1]->setImage({});
  } else {
    const auto pitch_value = overlays_.value("cam_angle");
    const std::optional<double> nominal = pitch_value.isDouble() ? std::optional<double>(pitch_value.toDouble()) : std::nullopt;
    const bool settling = overlays_.value("cam_settling").toBool();
    const double corridor_half = overlays_.value("corridor_half_m").toDouble(0.025);
    const TopDownCalib calib = parse_calib(overlays_.value("calib").toObject());
    const double pitch_limit = overlays_.value("pitch_correction_limit_deg").toDouble();
    const double max_pitch = overlays_.value("pitch_correction_max_camera_deg").toDouble(25.0);
    const auto corrected = !settling && nominal && pitch_limit > 0.0 && std::abs(*nominal) <= max_pitch
      ? fit_zone_pitch(result.polygon, bgr.cols, bgr.rows, calib, *nominal, pitch_limit,
                       overlays_.value("zone_long_edge_m").toDouble(.66))
      : std::nullopt;
    const auto pitch = corrected ? std::optional<double>(corrected->pitch) : nominal;
    const auto project = [&](double px, double py, cv::Point2d &ground) {
      return pitch && !settling && ground_project(camera_ray(px, py, bgr.cols, bgr.rows, calib), *pitch, calib, ground)
        && cv::norm(ground) <= 6.0;
    };

    struct ProjObj {
      QString name;
      double fx{0.0}, ry{0.0}, dist{0.0}, ux{1.0}, uy{0.0};
      bool eligible{false}, selected{false}, blocked{false};
    };
    std::vector<ProjObj> proj_objs;
    for (const auto &raw : boxes) {
      const auto box = raw.toArray();
      if (box.size() != 5) continue;
      const QString name = box[0].toString();
      if (name != "green" && name != "orange" && name != "black" && name != "blue") continue;
      const double px = 0.5 * (box[1].toDouble() + box[3].toDouble());
      const double py = box[4].toDouble();
      cv::Point2d ground;
      if (!project(px, py, ground)) continue;
      const double dist = cv::norm(ground);
      if (dist <= 0.05) continue;
      ProjObj po;
      po.name = name;
      po.fx = ground.x;
      po.ry = ground.y;
      po.dist = dist;
      po.ux = ground.x / dist;
      po.uy = ground.y / dist;
      po.eligible = (name == "green" || name == "black" || name == "orange");
      po.selected = same_box(box, selected_box);
      proj_objs.push_back(std::move(po));
    }
    for (std::size_t i = 0; i < proj_objs.size(); ++i) {
      if (!proj_objs[i].eligible) continue;
      for (std::size_t j = 0; j < proj_objs.size(); ++j) {
        if (i == j) continue;
        const double proj = proj_objs[j].fx * proj_objs[i].ux + proj_objs[j].ry * proj_objs[i].uy;
        if (proj > 0.05 && proj < proj_objs[i].dist - 0.025) {
          const double perp = std::abs(proj_objs[j].fx * proj_objs[i].uy - proj_objs[j].ry * proj_objs[i].ux);
          if (perp < corridor_half + block_radius(proj_objs[j].name)) {
            proj_objs[i].blocked = true;
            break;
          }
        }
      }
    }

    std::vector<cv::Point2d> safety_ground;
    if (corrected && safety_enabled_) {
      safety_ground.assign(corrected->corners.begin(), corrected->corners.end());
    } else if (safety_enabled_ && result.status.full) {
      for (const auto &pt : result.polygon) {
        cv::Point2d ground;
        if (!project(pt.x, pt.y, ground)) {
          safety_ground.clear();
          break;
        }
        safety_ground.push_back(ground);
      }
      if (std::any_of(safety_ground.begin(), safety_ground.end(), [&](const auto &a) {
        return std::any_of(safety_ground.begin(), safety_ground.end(),
          [&](const auto &b) { return cv::norm(a - b) > .95; });
      })) safety_ground.clear();
    }

    double max_r = 1.5;
    for (const auto &po : proj_objs) max_r = std::max(max_r, po.dist + 0.18);
    for (const auto &sg : safety_ground) max_r = std::max(max_r, cv::norm(sg) + 0.15);

    const int S = 520;
    const int cx_map = S / 2, cy_map = S - 42;
    const double scale_px = (S - 72) / max_r;
    const auto g2p = [&](double fwd_m, double right_m) -> cv::Point {
      return {qRound(cx_map + right_m * scale_px), qRound(cy_map - fwd_m * scale_px)};
    };

    cv::Mat map(S, S, CV_8UC3, cv::Scalar(248, 250, 252));
    const double range_step = max_r <= 1.8 ? .3 : max_r <= 3.2 ? .5 : 1.0;
    for (double rm = range_step; rm <= max_r + 0.05; rm += range_step) {
      const int rad = qRound(rm * scale_px);
      cv::ellipse(map, {cx_map, cy_map}, {rad, rad}, 0, -165, -15, {220, 225, 232}, 1, cv::LINE_AA);
      cv::putText(map, cv::format("%.1fm", rm), {cx_map + 4, std::max(14, cy_map - rad + 13)},
                  cv::FONT_HERSHEY_SIMPLEX, 0.38, {135, 145, 158}, 1, cv::LINE_AA);
    }
    for (int deg : {-45, 0, 45}) {
      const double rad = deg * 3.14159265358979323846 / 180.0;
      cv::line(map, {cx_map, cy_map}, g2p(max_r * std::cos(rad), max_r * std::sin(rad)),
               {226, 230, 236}, 1, cv::LINE_AA);
    }

    // 先画投影后的安全区多边形
    if (safety_ground.size() >= 3) {
      std::vector<cv::Point> sp_px;
      sp_px.reserve(safety_ground.size());
      for (const auto &sg : safety_ground) sp_px.push_back(g2p(sg.x, sg.y));
      cv::Scalar scol(200, 60, 200);
      const std::vector<std::vector<cv::Point>> sp_arr{sp_px};
      cv::Mat ov = map.clone();
      cv::fillPoly(ov, sp_arr, scol);
      cv::addWeighted(ov, 0.25, map, 0.75, 0.0, map);
      cv::polylines(map, sp_arr, true, scol, 2, cv::LINE_AA);
    }

    // 再画全部目标的进爪通道（先红后绿，确保选中和可抓通道清晰在前）
    cv::Mat cov = map.clone();
    for (const auto &po : proj_objs) {
      if (!po.eligible || po.blocked) continue;
      const double hw = corridor_half + 0.02;
      const double nx = -po.uy, ny = po.ux;
      const double end_d = std::max(0.08, po.dist - 0.025);
      std::vector<cv::Point> band{
        g2p(po.ux * 0.05 - nx * hw, po.uy * 0.05 - ny * hw),
        g2p(po.ux * end_d - nx * hw, po.uy * end_d - ny * hw),
        g2p(po.ux * end_d + nx * hw, po.uy * end_d + ny * hw),
        g2p(po.ux * 0.05 + nx * hw, po.uy * 0.05 + ny * hw),
      };
      cv::fillPoly(cov, std::vector<std::vector<cv::Point>>{band},
                   po.selected ? cv::Scalar(110, 235, 195) : cv::Scalar(150, 230, 170));
    }
    cv::addWeighted(cov, 0.42, map, 0.58, 0.0, map);

    for (const auto &po : proj_objs) {
      if (!po.eligible) continue;
      const cv::Point dst = g2p(po.fx, po.ry);
      if (po.blocked) {
        cv::line(map, {cx_map, cy_map}, dst, {85, 85, 225}, 1, cv::LINE_AA);
      } else {
        cv::line(map, {cx_map, cy_map}, dst, po.selected ? cv::Scalar(0, 195, 220) : cv::Scalar(40, 165, 70),
                 po.selected ? 2 : 1, cv::LINE_AA);
      }
    }

    // 最后画各物块圆点与标注
    for (const auto &po : proj_objs) {
      const cv::Point p = g2p(po.fx, po.ry);
      const int rp = std::max(5, qRound(block_radius(po.name) * scale_px));
      cv::Scalar col(140, 140, 140);
      if (po.name == "green") col = {50, 180, 50};
      else if (po.name == "orange") col = {0, 130, 255};
      else if (po.name == "black") col = {35, 35, 35};
      else if (po.name == "blue") col = {225, 135, 40};
      cv::circle(map, p, rp, col, -1, cv::LINE_AA);
      if (po.selected) {
        cv::circle(map, p, rp + 4, {0, 210, 255}, 2, cv::LINE_AA);
      } else if (po.blocked) {
        cv::line(map, {p.x - 5, p.y - 5}, {p.x + 5, p.y + 5}, {0, 0, 230}, 2);
        cv::line(map, {p.x - 5, p.y + 5}, {p.x + 5, p.y - 5}, {0, 0, 230}, 2);
      }
      cv::putText(map, cv::format("%c%.2f", po.name.toUpper().at(0).toLatin1(), po.dist),
                  {p.x + rp + 3, p.y + 4}, cv::FONT_HERSHEY_SIMPLEX, 0.36, {45, 50, 60}, 1, cv::LINE_AA);
    }
    cv::circle(map, {cx_map, cy_map}, 7, {45, 55, 70}, -1, cv::LINE_AA);
    QString top_badge = settling ? "相机调整中" : "俯角未知";
    if (pitch && !settling)
      top_badge = QString("%1° · %2 · r=%3m").arg(*pitch + calib.pitch_off, 0, 'f', 1)
        .arg(corrected ? "长边校正" : "舵机角度").arg(corridor_half, 0, 'f', 3);
    if (!settling && result.status.detected && safety_ground.empty()) top_badge += " · 轮廓不足";
    views_[1]->setImage(QImage(map.data, map.cols, map.rows, map.step, QImage::Format_BGR888).copy(), top_badge);
  }

  // [2] 第二行第一列：紫色安全区外框掩膜。
  if (hsv_valid) {
    cv::Mat combined = cv::Mat::zeros(bgr.size(), CV_8UC3);
    if (!debug.purple.empty()) {
      cv::Mat dst = combined(debug.roi);
      const cv::Mat bgr_purple[]{debug.purple * 0.85, debug.purple * 0.20, debug.purple * 0.85};
      cv::merge(bgr_purple, 3, dst);
    }
    views_[2]->setImage(QImage(combined.data, combined.cols, combined.rows, combined.step, QImage::Format_BGR888).copy());
  } else {
    views_[2]->setImage({});
  }

  // [3] 第二行第二列：地面颜色、取样框和占比。
  cv::Mat ground;
  bgr.convertTo(ground, -1, .30);
  const int ground_color = mask_color > 0 ? mask_color : (ground_team_ == "red" ? 1 : ground_team_ == "blue" ? 2 : 0);
  QString badge = "等待队伍";
  if (ground_color > 0) {
    badge = "HSV 阈值无效";
    const auto range = hsv(ground_color);
    if (vision_pkg::valid_hsv(range)) {
      cv::Mat mask, scaled_mask;
      const double ratio = detector_.check_ground(bgr, range, &mask);
      cv::resize(mask, scaled_mask, ground_roi.size(), 0, 0, cv::INTER_NEAREST);
      ground(ground_roi).setTo(ground_color == 1 ? cv::Scalar(50, 65, 255) : cv::Scalar(255, 140, 45), scaled_mask);
      badge = QString("%1 · %2%").arg(hsv_color_->itemText(ground_color)).arg(ratio * 100, 0, 'f', 1);
    }
  }
  cv::rectangle(ground, ground_roi, {65, 210, 255}, thickness, cv::LINE_AA);
  views_[3]->setImage(QImage(ground.data, ground.cols, ground.rows, ground.step, QImage::Format_BGR888).copy(), badge);
}
