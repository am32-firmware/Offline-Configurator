#include "widget.h"
#include "BF_ROOTLOADER.h"
#include "defaults.h"
#include "firmwarevalidation.h"
#include "fourwayif.h"
#include "hexfile.h"
#include "ui_widget.h"
// #include "bluejaymelody.h"
#include "music.h"

#include <QCheckBox>
#include <QComboBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFileDialog>
#include <QLineEdit>
#include <QMessageBox>
#include <QScrollBar>
#include <QSlider>
#include <QtSerialPort/QSerialPort>
#include <QSerialPortInfo>
#include <QTextStream>
#include <QTimer>
#include <QTimerEvent>
#include <QTextStream>
#include <QThread>

// magic-address / protocol-version constants and the deviceInfo parsing now
// live in fourwayif.h so the GUI and the CLI share them.

Widget::Widget(QWidget *parent)
    : QWidget(parent), ui(new Ui::Widget), four_way(new FourWayIF), RL(new BF_ROOTLOADER),
      //  msg_console(new OutConsole),
      m_serial(new QSerialPort(this)),
      input_buffer(new QByteArray),
      bluejay_tune(new QByteArray),
      eeprom_buffer(new QByteArray),
      music_buffer(new QByteArray) {
  ui->setupUi(this);
  QComboBox *signalBox = ui->signalComboBox;
  for (int i = 0; i < signalBox->count(); ++i) {
    signalBox->setItemData(i, i);
  }
  for (int channel = 1; channel <= 8; ++channel) {
    signalBox->addItem(tr("CRSF Channel %1").arg(channel), 10 + channel);
  }
  // ui->tabWidget->removeTab(4); // todo make these visible
  ui->tabWidget->removeTab(5);  // remove led tab for now
  this->setWindowTitle("ESC Config Tool 2.00 - For firmware version 2.21 and higher");

  serialInfoStuff();

  QTimer *timer = new QTimer(this);
  connect(timer, SIGNAL(timeout()), this, SLOT(serialInfoStuff()));
  timer->start(2000);

  //  connect(m_serial, &QSerialPort::readyRead, this, &Widget::readData);  //
  //  an interrupt for reading serial

  //   connect(msg_console, &OutConsole::getData, this, &Widget::writeData);

  //  myButton->seCheckable(true);

  hide4wayButtons(true);
  hideESCSettings(true);
  hideEEPROMSettings(true);
  ui->writeBinary->setHidden(true);
  // ui->VerifyFlash->setHidden(true);
  // ui->MusicTextEdit->setHidden(false);
  // ui->uploadMusic->setHidden(false);

  ui->passthoughButton->setHidden(true);
  ui->endPassthrough->setHidden(true);
  // ui->devFrame->setHidden(true);
}

Widget::~Widget() { delete ui; }

// ---------------------------------------------------------------------------
// EEPROM <-> UI field table
//
// The 48-byte EEPROM layout (see defaults.h) is bound to UI controls in four
// places: reading settings from a connected ESC (connectMotor), reading
// settings from a saved .bin (loadConfig), and writing settings back to a
// byte buffer for flashing (on_writeEEPROM_clicked) or saving to disk
// (on_saveConfigButton_clicked). Those used to be four hand-written ~90-line
// blocks that had to be kept in sync by hand. eepromFieldTable() is now the
// single place that lists every field's offset, valid range and UI control;
// applyBufferToUi()/buildBufferFromUi() walk it generically.
namespace {

bool firmwareAtLeast(const QByteArray &buffer, uint8_t major, uint8_t minor) {
  const uint8_t firmwareMajor = (uint8_t)buffer.at(3);
  const uint8_t firmwareMinor = (uint8_t)buffer.at(4);
  return firmwareMajor > major ||
         (firmwareMajor == major && firmwareMinor >= minor);
}

EepromField makeCheckboxField(int offset, const char *name, QCheckBox *box) {
  EepromField f;
  f.offset = offset;
  f.name = name;
  f.minValue = 0;
  f.maxValue = 1;
  f.toUi = [box](uint8_t v) { box->setChecked(v == 0x01); };
  f.fromUi = [box]() -> uint8_t { return box->isChecked() ? 0x01 : 0x00; };
  return f;
}

EepromField makeSliderField(int offset, const char *name, int minV, int maxV,
                            QSlider *slider) {
  EepromField f;
  f.offset = offset;
  f.name = name;
  f.minValue = minV;
  f.maxValue = maxV;
  f.toUi = [slider](uint8_t v) { slider->setValue(v); };
  f.fromUi = [slider]() -> uint8_t { return (uint8_t)slider->value(); };
  return f;
}

EepromField makeComboBoxField(int offset, const char *name, int minV, int maxV,
                              QComboBox *box) {
  EepromField f;
  f.offset = offset;
  f.name = name;
  f.minValue = minV;
  f.maxValue = maxV;
  f.toUi = [box](uint8_t v) { box->setCurrentIndex(v); };
  f.fromUi = [box]() -> uint8_t { return (uint8_t)box->currentIndex(); };
  return f;
}

// Current-limit line edits display the raw byte multiplied by `scale`.
EepromField makeScaledLineEditField(int offset, const char *name, int minV,
                                    int maxV, QLineEdit *edit, int scale) {
  EepromField f;
  f.offset = offset;
  f.name = name;
  f.minValue = minV;
  f.maxValue = maxV;
  f.toUi = [edit, scale](uint8_t v) {
    edit->setText(QString::number((int)v * scale));
  };
  f.fromUi = [edit, scale]() -> uint8_t {
    return (uint8_t)(edit->text().toInt() / scale);
  };
  return f;
}

// Two checkboxes packed into one byte as a 3-way exclusive choice:
// neither checked -> 0, boxOne -> 1, boxTwo -> 2.
EepromField makeExclusiveCheckboxField(int offset, const char *name,
                                       QCheckBox *boxOne, QCheckBox *boxTwo) {
  EepromField f;
  f.offset = offset;
  f.name = name;
  f.minValue = 0;
  f.maxValue = 2;
  f.toUi = [boxOne, boxTwo](uint8_t v) {
    boxOne->setChecked(v == 0x01);
    boxTwo->setChecked(v == 0x02);
  };
  f.fromUi = [boxOne, boxTwo]() -> uint8_t {
    if (boxOne->isChecked())
      return 0x01;
    if (boxTwo->isChecked())
      return 0x02;
    return 0x00;
  };
  return f;
}

}  // namespace

std::vector<EepromField> Widget::eepromFieldTable() {
  std::vector<EepromField> f;

  f.push_back(makeSliderField(5, "maxRoc", 1, 200, ui->maxRocSlider));
  f.push_back(makeSliderField(6, "minDuty", 0, 50, ui->minDutySlider));
  f.push_back(makeCheckboxField(7, "disableStickCalib", ui->disableStickCalibCheckbox));
  f.push_back(makeSliderField(8, "absoluteVoltageCutoff", 0, 99, ui->absoluteVoltageSlider));
  f.push_back(makeScaledLineEditField(9, "currentLimitP", 0, 500, ui->currentLimitPedit, 2));
  f.push_back(makeScaledLineEditField(10, "currentLimitI", 0, 255, ui->currentLimitIedit, 1));
  f.push_back(makeScaledLineEditField(11, "currentLimitD", 0, 500, ui->currentLimitDedit, 2));
  f.push_back(makeSliderField(12, "activeBrakePower", 0, 10, ui->activeBrakeSlider));
  f.push_back(makeComboBoxField(13, "brakeType", 0, 7, ui->brakeComboBox));
  {
    EepromField demag = makeComboBoxField(14, "demagCompensation", 0, 4,
                                         ui->demagCompensationComboBox);
    // Firmware treats blank/reserved values from older configurations as off.
    QComboBox *box = ui->demagCompensationComboBox;
    demag.toUi = [box](uint8_t v) { box->setCurrentIndex(v <= 4 ? v : 0); };
    f.push_back(demag);
  }

  f.push_back(makeCheckboxField(17, "directionReversed", ui->rvCheckBox));
  f.push_back(makeCheckboxField(18, "bidirectionalMode", ui->biDirectionCheckbox));
  f.push_back(makeCheckboxField(19, "sinusoidalStartup", ui->sinCheckBox));
  f.push_back(makeCheckboxField(20, "complementaryPwm", ui->comp_pwmCheckbox));
  f.push_back(makeExclusiveCheckboxField(21, "pwmFrequencyMode", ui->varPWMCheckBox, ui->autoPWM));
  f.push_back(makeCheckboxField(22, "stuckRotorProtection", ui->stuckProtectionBox));
  f.push_back(makeSliderField(23, "timingAdvance", 10, 42, ui->timingAdvanceSlider));
  f.push_back(makeSliderField(24, "pwmFrequency", 8, 144, ui->pwmFreqSlider));
  f.push_back(makeSliderField(25, "startupPower", 50, 150, ui->startupPowerSlider));
  f.push_back(makeSliderField(26, "motorKV", 0, 255, ui->motorKVSlider));
  f.push_back(makeSliderField(27, "motorPoles", 2, 36, ui->motorPolesSlider));
  f.push_back(makeExclusiveCheckboxField(28, "brakeOnStopMode", ui->brakecheckbox, ui->activeBrakeCheckbox));
  f.push_back(makeCheckboxField(29, "antiStallProtection", ui->antiStallBox));

  // Fields 30-35 (eeprom version 0x01+): forced to legacy defaults instead of
  // read from the buffer when talking to a device still on eeprom version 0.
  {
    EepromField beep = makeSliderField(30, "beepVolume", 0, 11, ui->beepVolumeSlider);
    beep.hasLegacyDefault = true;
    beep.legacyDefault = 5;
    f.push_back(beep);

    EepromField telem = makeCheckboxField(31, "telemetry30ms", ui->thirtymsTelemBox);
    telem.hasLegacyDefault = true;
    telem.legacyDefault = 0x00;
    f.push_back(telem);

    EepromField servoLow = makeSliderField(32, "servoLow", 0, 255, ui->servoLowSlider);
    servoLow.hasLegacyDefault = true;
    servoLow.legacyDefault = 128;
    f.push_back(servoLow);

    EepromField servoHigh = makeSliderField(33, "servoHigh", 0, 255, ui->servoHighSlider);
    servoHigh.hasLegacyDefault = true;
    servoHigh.legacyDefault = 128;
    f.push_back(servoHigh);

    EepromField servoNeutral = makeSliderField(34, "servoNeutral", 0, 255, ui->servoNeutralSlider);
    servoNeutral.hasLegacyDefault = true;
    servoNeutral.legacyDefault = 128;
    f.push_back(servoNeutral);

    EepromField servoDeadBand = makeSliderField(35, "servoDeadBand", 1, 100, ui->servoDeadBandSlider);
    servoDeadBand.hasLegacyDefault = true;
    servoDeadBand.legacyDefault = 50;
    f.push_back(servoDeadBand);
  }

  // Fields 36-46 (eeprom version 0x01+): left untouched on read when talking
  // to a device still on eeprom version 0 (matches original behavior).
  {
    EepromField lowVCutoff = makeExclusiveCheckboxField(36, "lowVoltageCutoff", ui->lowVoltageCuttoffBox, ui->absoluteVotlageCheckbox);
    lowVCutoff.versionGatedSkip = true;
    f.push_back(lowVCutoff);

    EepromField lowVThresh = makeSliderField(37, "lowVoltageThreshold", 0, 100, ui->lowVoltageThresholdSlider);
    lowVThresh.versionGatedSkip = true;
    f.push_back(lowVThresh);

    EepromField rcReverse = makeCheckboxField(38, "rcCarReverse", ui->rcCarReverse);
    rcReverse.versionGatedSkip = true;
    f.push_back(rcReverse);

    EepromField hallSensors = makeCheckboxField(39, "hallSensors", ui->hallSensorCheckbox);
    hallSensors.versionGatedSkip = true;
    f.push_back(hallSensors);

    EepromField sineStartup = makeSliderField(40, "sineStartupRange", 5, 25, ui->sineStartupSlider);
    sineStartup.versionGatedSkip = true;
    f.push_back(sineStartup);

    EepromField dragBrake = makeSliderField(41, "dragBrakeStrength", 1, 10, ui->dragBrakeSlider);
    dragBrake.versionGatedSkip = true;
    f.push_back(dragBrake);

    EepromField runningBrake = makeSliderField(42, "runningBrakeStrength", 1, 10, ui->runningBrakeStrength);
    runningBrake.versionGatedSkip = true;
    f.push_back(runningBrake);

    EepromField temperature = makeSliderField(43, "temperatureLimit", 70, 145, ui->temperatureSlider);
    temperature.versionGatedSkip = true;
    {  // raw < 70 is legacy/uninitialized data -> falls back to the "disabled" value
      QSlider *slider = ui->temperatureSlider;
      temperature.toUi = [slider](uint8_t v) { slider->setValue(v < 70 ? 142 : v); };
    }
    f.push_back(temperature);

    EepromField current = makeSliderField(44, "currentProtectionLevel", 1, 102, ui->currentSlider);
    current.versionGatedSkip = true;
    f.push_back(current);

    EepromField sineMode = makeSliderField(45, "sineModeStrength", 1, 10, ui->sineModePowerSlider);
    sineMode.versionGatedSkip = true;
    {  // raw > 10 is invalid legacy data -> falls back to the default strength
      QSlider *slider = ui->sineModePowerSlider;
      sineMode.toUi = [slider](uint8_t v) { slider->setValue(v > 10 ? 5 : v); };
    }
    f.push_back(sineMode);

    QComboBox *box = ui->signalComboBox;
    EepromField signalType;
    signalType.offset = 46;
    signalType.name = "signalType";
    signalType.minValue = 0;
    signalType.maxValue = 18;
    signalType.toUi = [box](uint8_t v) { box->setCurrentIndex(box->findData(v)); };
    signalType.fromUi = [box]() -> uint8_t { return box->currentData().toUInt(); };
    signalType.versionGatedSkip = true;
    f.push_back(signalType);
  }

  f.push_back(makeCheckboxField(47, "autoTiming", ui->AutoTimingButton));

  return f;
}

// Applies a 48-byte EEPROM buffer (from a connected ESC or a loaded .bin) to
// the UI controls. Mirrors the version-0 special-casing that used to be
// duplicated between connectMotor() and loadConfig().
void Widget::applyBufferToUi(const QByteArray &buffer) {
  const bool supportsDemag = firmwareAtLeast(buffer, 2, 22);
  ui->demagCompensationComboBox->setVisible(supportsDemag);
  ui->demagCompensationLabel->setVisible(supportsDemag);
  const bool supportsZeroThrottle = firmwareAtLeast(buffer, 2, 21);
  ui->brakeComboBox->setVisible(supportsZeroThrottle);
  ui->label_42->setVisible(supportsZeroThrottle);
  const uint8_t eepromVersion = (uint8_t)buffer.at(1);
  for (const EepromField &field : eepromFieldTable()) {
    if (field.versionGatedSkip && eepromVersion == 0) {
      continue;
    }
    const uint8_t raw = (field.hasLegacyDefault && eepromVersion == 0)
                            ? field.legacyDefault
                            : (uint8_t)buffer.at(field.offset);
    field.toUi(raw);
  }
}

// Builds a 48-byte EEPROM buffer from `base` (typically eeprom_buffer) with
// every UI-bound field overwritten by the current UI state. Used for both
// flashing (on_writeEEPROM_clicked) and saving to disk (on_saveConfigButton_clicked).
QByteArray Widget::buildBufferFromUi(const QByteArray &base) {
  QByteArray out;
  for (int i = 0; i < 48; i++) {
    out.append(base.at(i));
  }
  for (const EepromField &field : eepromFieldTable()) {
    // Preserve unsupported settings rather than writing hidden control values.
    if ((field.offset == 13 && !firmwareAtLeast(base, 2, 21)) ||
        (field.offset == 14 && !firmwareAtLeast(base, 2, 22)) ||
        (field.offset == 46 && (base.at(1) == 0 || ui->signalComboBox->currentIndex() < 0))) {
      continue;
    }
    out[field.offset] = (char)field.fromUi();
  }
  return out;
}

void Widget::on_sendButton_clicked() { connectSerial(); }

void Widget::closeSerialPort() {
  if (m_serial->isOpen())
    m_serial->close();
  showStatusMessage(tr("Disconnected"));
}

void Widget::loadBinFile() {
  filename = QFileDialog::getOpenFileName(this, tr("Open File"),
                                          "c:", tr("All Files (*.*)"));
  // ui->textEdit->setPlainText(filename);
  ui->writeBinary->setHidden(false);
  // ui->VerifyFlash->setHidden(false);
}

void Widget::showStatusMessage(const QString &message) {
  ui->label_2->setText(message);
}

void Widget::serialInfoStuff() {
  if (m_serial->isOpen()) {
    return;
  }

  // qInfo("called serial info");
  const auto infos = QSerialPortInfo::availablePorts();
  //   qInfo("number of ports : %d ", infos.size());

  if (infos.size() == number_of_ports) {
    return;
  }
  number_of_ports = infos.size();

  ui->serialSelectorBox->clear();
  ui->serialSelectorBox->addItem("Select Port");

  QString s;

  for (const QSerialPortInfo &info :
       infos) {  // here we should add to drop down menu

    ui->serialSelectorBox->addItem(info.portName());
    //  m_serial->setPortName(info.portName());
    s = s + QObject::tr("Port: ") + info.portName() + "\n" +
        QObject::tr("Location: ") + info.systemLocation() + "\n" +
        QObject::tr("Description: ") + info.description() + "\n" +
        QObject::tr("Manufacturer: ") + info.manufacturer() + "\n" +
        QObject::tr("Serial number: ") + info.serialNumber() + "\n" +
        QObject::tr("Vendor Identifier: ") +
        (info.hasVendorIdentifier()
             ? QString::number(info.vendorIdentifier(), 16)
             : QString()) +
        "\n" + QObject::tr("Product Identifier: ") +
        (info.hasProductIdentifier()
             ? QString::number(info.productIdentifier(), 16)
             : QString()) +
        "\n";
  }
  // ui->textEdit->setPlainText(s);
}

void Widget::connectSerial() {
  if (ui->checkBox_2->isChecked()) {
    four_way->direct = true;
    m_serial->setBaudRate(m_serial->Baud19200);
    if (ui->tabWidget->count() == 5) {
      ui->tabWidget->removeTab(2);
      showSingleMotor(true);
    }

  } else {
    ui->tabWidget->insertTab(2, ui->tab_3, "Motor Control");
    showSingleMotor(false);
    four_way->direct = false;
    m_serial->setBaudRate(m_serial->Baud115200);
  }

  m_serial->setPortName(ui->serialSelectorBox->currentText());

  m_serial->setDataBits(m_serial->Data8);
  m_serial->setParity(m_serial->NoParity);
  m_serial->setStopBits(m_serial->OneStop);
  m_serial->setFlowControl(m_serial->NoFlowControl);

  if (m_serial->open(QIODevice::ReadWrite)) {
    ui->ConnectedButton->setCheckable(true);
    ui->ConnectedButton->setChecked(true);
    ui->escStatusLabel->setText("Select Motor");
    showStatusMessage(tr("Connected to %1 : %2, %3, %4, %5, %6")
                          .arg(m_serial->portName())
                          .arg(m_serial->dataBits())
                          .arg(m_serial->baudRate())
                          .arg(m_serial->parity())
                          .arg(m_serial->stopBits())
                          .arg(m_serial->flowControl()));

    hide4wayButtons(false);
    QByteArray passthroughenable2;  // payload  empty here
    four_way->passthrough_started = true;

    four_way->ack_required = false;
    if (four_way->direct == false) {
      parseMSPMessage = true;
      send_mspCommand(0x68, passthroughenable2);
      m_serial->waitForBytesWritten(100);
      while (m_serial->waitForReadyRead(100)) {
      }
      readData();
      send_mspCommand(0xf5, passthroughenable2);
      m_serial->waitForBytesWritten(100);
    }

  } else {
    QMessageBox::critical(this, tr("Error"), m_serial->errorString());

    showStatusMessage(tr("Open error"));
  }
}

void Widget::on_disconnectButton_clicked() {
  if (m_serial->isOpen()) {
    hide4wayButtons(true);
    hideESCSettings(true);
    hideEEPROMSettings(true);
    writeData(four_way->makeFourWayCommand(0x34, 0x00));
    m_serial->waitForBytesWritten(500);
    while (m_serial->waitForReadyRead(500)) {
      QByteArray data = m_serial->readAll();
    }
    send_mspCommand(
        0x44,
        0x00);  // reset the FC, otherwise it can hold the last throttle value;
    m_serial->waitForBytesWritten(500);
    while (m_serial->waitForReadyRead(500)) {
      QByteArray data = m_serial->readAll();
    }
    parseMSPMessage = true;
    readData();

    four_way->passthrough_started = false;
    ui->ConnectedButton->setChecked(false);
    ui->ConnectedButton->setCheckable(false);
    allup();
  }
  closeSerialPort();
}

void Widget::readInitData() {
  QByteArray data = m_serial->readAll();
  if (!data.isEmpty()) {
    qInfo("read data size next");
    // Direct adapters may echo the 21-byte init command. Keep only the
    // trailing deviceInfo reply, then validate its signature and ACK before
    // indexing or accepting target metadata.
    if (data.size() >= 30)
      data = data.right(9);

    if (data.size() == 9 && data[0] == '4' && data[1] == '7' &&
        data[2] == '1' && data[8] == (char)0x30) {
      // shared deviceInfo parsing (direct framing: echo already stripped above)
      four_way->parseDeviceInfo(data, /*direct=*/true);
      ui->escStatusLabel->setText("Connected");
      four_way->ESC_connected = true;
      hideESCSettings(false);
    } else {
      hideESCSettings(true);
      four_way->ESC_connected = false;
    }
  } else {
    four_way->ESC_connected = false;
  }
}
void Widget::readData() {
  qInfo("reading");
  QByteArray data = m_serial->readAll();

  if (data.size() != 0) {
    if (four_way->passthrough_started) {
      qInfo("passthrough started");
    }

    if (!four_way->passthrough_started) {
      qInfo("no-passthrough started");
    }

    //   qInfo("size of data : %d ", data.size());
    //   QByteArray data_hex_string = data.toHex();
    if (four_way->passthrough_started) {
      if (four_way->ack_required == true) {
        if (data.size() < 3) {
          ui->StatusLabel->setText("No Response From ESC");
          return;
        }
        // shared CRC/ACK/payload + deviceInfo parsing (see FourWayIF)
        QByteArray payload;
        if (four_way->parseFourWayResponse(data, payload)) {
          ui->StatusLabel->setText("GOOD ACK FROM IF");
          if (data[1] == (char)0x3a) {  // read response
            *input_buffer = payload;
            qInfo("GOOD ACK FROM ESC -- read");
            hideESCSettings(false);
            hideEEPROMSettings(false);
          }
          if (data[1] == (char)0x3b) {
            qInfo("GOOD ACK FROM ESC -- WRITE");
          }
          if (data[1] == (char)0x37) {  // deviceInfo (parsed in parseFourWayResponse)
            hideESCSettings(false);
            ui->escStatusLabel->setText("Connected");
          }
        } else {
          if (data[1] == (char)0x3b) {
            qInfo("BAD ACK FROM ESC -- WRITE");
          }
          ui->StatusLabel->setText(four_way->ack_type == CRC_ERROR
                                       ? "BAD OR NO ACK FROM ESC"
                                       : "BAD OR NO ACK FROM IF");
        }
      } else {
        qInfo("no ack required");
      }
    }
  }

  if (parseMSPMessage) {
    parseMSPMessage = false;
    ////        if(data.size() == 59){
    ////        if(data[0] == 0x24 && data[2] == 0x3e){
    ////          rpm =  (uint8_t)data[6] | (uint8_t(data[7])<<8);
    ////          qInfo("RPM : %d ", rpm);
    ////        }
    ////        }
    //        if(data.size() == 22){
    //        if(data[0] == char(0x24) && data[2] == char(0x3e)){
    //          motor1throttle =  (uint8_t)data[5] | (uint8_t(data[6])<<8);
    //          motor2throttle =  (uint8_t)data[7] | (uint8_t(data[8])<<8);
    //          motor3throttle =  (uint8_t)data[9] | (uint8_t(data[10])<<8);
    //          motor4throttle =  (uint8_t)data[11] | (uint8_t(data[12])<<8);

    //          qInfo("Throttle 1 : %d ", motor1throttle);
    //          qInfo("Throttle 2 : %d ", motor2throttle);
    //          qInfo("Throttle 3: %d ", motor3throttle);
    //          qInfo("Throttle 4 : %d ", motor4throttle);

    //          ui->horizontalSlider->setValue(motor1throttle);
    //          ui->m1MSPSlider->setValue(motor1throttle);
    //          ui->m2MSPSlider->setValue(motor2throttle);
    //          ui->m3MSPSlider->setValue(motor3throttle);
    //          ui->m4MSPSlider->setValue(motor4throttle);
    //          QString s = QString::number(motor1throttle);
    //          ui->lineEdit->setText(s);
    //        }
    //        }
  }
}

void Widget::writeData(const QByteArray &data) { m_serial->write(data); }

QByteArray Widget::directReply(const QByteArray &command, int replySize,
                               int idleMs, int totalMs) {
  m_serial->readAll();
  writeData(command);
  m_serial->waitForBytesWritten(idleMs);

  QByteArray response;
  QElapsedTimer timer;
  timer.start();
  while (timer.elapsed() < totalMs) {
    if (m_serial->waitForReadyRead(idleMs)) {
      response += m_serial->readAll();
    } else if (!response.isEmpty()) {
      break;
    }
    if (response.startsWith(command) &&
        response.size() >= command.size() + replySize) {
      response.remove(0, command.size());
      break;
    }
  }
  return response.size() == replySize ? response : QByteArray();
}

bool Widget::readDirectRegion(uint16_t address, int size, QByteArray &out) {
  out.clear();
  if (size < 1 || size > 256)
    return false;

  const QByteArray addressReply = directReply(RL->setAddress(address), 1);
  if (addressReply.size() != 1 || (uint8_t)addressReply[0] != 0x30)
    return false;

  const QByteArray command = RL->readFlash((uint8_t)(size & 0xff));
  const QByteArray response = directReply(command, size + 3);
  if (response.size() != size + 3 ||
      (uint8_t)response[size + 2] != 0x30 ||
      !RL->checkCRC(response.left(size + 2), size + 2)) {
    return false;
  }
  out = response.left(size);
  return true;
}

bool Widget::waitForFourWayReply(QByteArray &payload, int timeoutMs) {
  payload.clear();
  QByteArray response;
  QElapsedTimer timer;
  timer.start();
  while (timer.elapsed() < timeoutMs) {
    response += m_serial->readAll();
    while (!response.isEmpty()) {
      const int marker = response.indexOf(char(0x2e));
      if (marker < 0) {
        response.clear();
        break;
      }
      response.remove(0, marker);
      if (response.size() < 5)
        break;
      const int length = (uint8_t)response[4];
      const int frameSize = (length == 0 ? 256 : length) + 8;
      if (response.size() < frameSize)
        break;
      const QByteArray frame = response.left(frameSize);
      response.remove(0, frameSize);
      if (four_way->parseFourWayResponse(frame, payload))
        return true;
    }
    const int remaining = timeoutMs - (int)timer.elapsed();
    if (remaining > 0)
      m_serial->waitForReadyRead(remaining);
  }
  return false;
}

bool Widget::readEepromImage(QByteArray &out) {
  static const int preserveSize = 1024;
  static const int chunkSize = 256;
  out.clear();
  for (int offset = 0; offset < preserveSize; offset += chunkSize) {
    QByteArray chunk;
    const uint16_t address = offset == 0
                                 ? eepromReadAddress()
                                 : four_way->eepromChunkAddress(offset);
    if (four_way->direct) {
      if (!readDirectRegion(address, chunkSize, chunk))
        return false;
    } else {
      four_way->ack_required = true;
      input_buffer->clear();
      writeData(four_way->makeFourWayReadCommand(chunkSize, address));
      m_serial->waitForBytesWritten(500);
      if (!waitForFourWayReply(chunk) || chunk.size() != chunkSize)
        return false;
    }
    out += chunk;
  }
  return out.size() == preserveSize;
}

bool Widget::writeEepromImage(const QByteArray &image) {
  static const int preserveSize = 1024;
  static const int chunkSize = 256;
  if (image.size() != preserveSize)
    return false;

  for (int offset = 0; offset < preserveSize; offset += chunkSize) {
    const QByteArray chunk = image.mid(offset, chunkSize);
    const uint16_t address = offset == 0
                                 ? eepromWriteAddress()
                                 : four_way->eepromChunkAddress(offset);
    four_way->ack_required = true;
    if (four_way->direct) {
      if (!sendDirect(chunk, chunk.size(), address))
        return false;
    } else {
      writeData(four_way->makeFourWayWriteCommand(chunk, chunk.size(), address));
      m_serial->waitForBytesWritten(500);
      QByteArray payload;
      if (!waitForFourWayReply(payload))
        return false;
    }
  }
  return true;
}

bool Widget::writeEepromPreserving(int offset,
                                   const QByteArray &replacement) {
  QByteArray image;
  if (offset < 0 || replacement.isEmpty() ||
      offset + replacement.size() > 1024 || !readEepromImage(image)) {
    return false;
  }
  image.replace(offset, replacement.size(), replacement);
  return writeEepromImage(image);
}

void Widget::on_sendMessageButton_clicked() {
  // const QByteArray data = ui->plainTextEdit->toPlainText().toLocal8Bit();
  // writeData(data);
}

uint8_t Widget::mspSerialChecksumBuf(uint8_t checksum, const uint8_t *data,
                                     int len) {
  while (len-- > 0) {
    checksum ^= *data++;
  }
  return checksum;
}

void Widget::on_pushButton_clicked() {
  four_way->ack_required = true;
  writeData(four_way->makeFourWayCommand(0x3f, 0x04));
}

void Widget::on_pushButton_2_clicked() {
  four_way->ack_required = true;
  writeData(four_way->makeFourWayCommand(0x37, 0x00));
}

void Widget::on_passthoughButton_clicked() {
  hide4wayButtons(false);
  QByteArray passthroughenable2;  // payload  empty here
  four_way->passthrough_started = true;
  parseMSPMessage = false;
  send_mspCommand(0xf5, passthroughenable2);
}

void Widget::on_horizontalSlider_sliderMoved(int position) {
  char highByteThrottle = (position >> 8) & 0xff;
  ;
  char lowByteThrottle = position & 0xff;

  QString s = QString::number(position);
  ui->lineEdit->setText(s);
  //    24 4d 3c 10 d6 d0 07 d0 07 d0 07 d0 07 00 00 00 00 00 00 00 00 c6
  QByteArray sliderThrottle;
  sliderThrottle.append((char)lowByteThrottle);   // motor 1
  sliderThrottle.append((char)highByteThrottle);  //
  sliderThrottle.append((char)lowByteThrottle);   // motor 2
  sliderThrottle.append((char)highByteThrottle);
  sliderThrottle.append((char)lowByteThrottle);
  sliderThrottle.append((char)highByteThrottle);
  sliderThrottle.append((char)lowByteThrottle);
  sliderThrottle.append((char)highByteThrottle);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);

  if (ui->checkBox->isChecked()) {
    send_mspCommand(0xd6, sliderThrottle);
    m_serial->waitForBytesWritten(200);
  }
}

void Widget::on_serialSelectorBox_currentTextChanged(const QString &arg1) {}

void Widget::send_mspCommand(uint8_t cmd, QByteArray payload) {
  QByteArray mspMsgOut;
  mspMsgOut.append((char)0x24);
  mspMsgOut.append((char)0x4d);
  mspMsgOut.append((char)0x3c);
  mspMsgOut.append((char)payload.length());
  mspMsgOut.append((char)cmd);
  if (payload.length() > 0) {
    mspMsgOut.append(payload);
  }

  uint8_t checksum = 0;
  for (int i = 3; i < mspMsgOut.length(); i++) {
    checksum ^= mspMsgOut[i];
  }
  mspMsgOut.append((char)checksum);
  writeData(mspMsgOut);
}

bool Widget::loadFirmwareImage(QByteArray &image, QString &error) {
  image.clear();
  error.clear();
  const QString suffix = QFileInfo(filename).suffix().toLower();
  bool originKnown = false;
  uint32_t origin = 0;

  if (suffix == "hex") {
    image = parseIntelHex(filename, &error, &origin);
    originKnown = true;
  } else if (suffix == "bin") {
    QFile inputFile(filename);
    if (!inputFile.open(QIODevice::ReadOnly)) {
      error = "Could not open firmware file";
      return false;
    }
    image = inputFile.readAll();
  } else {
    error = "Select a .bin or .hex file";
    return false;
  }

  if (!error.isEmpty())
    return false;
  if (image.isEmpty()) {
    error = "Firmware image is empty";
    return false;
  }
  if (!validateFirmwareImage(image, *four_way, originKnown, origin, &error))
    return false;
  return true;
}

void Widget::resetESC() {
  if (four_way->direct) {
    QByteArray reset;
    reset.append(char(0x00));
    reset.append(char(0x00));
    reset.append(char(0x00));
    reset.append(char(0x00));
    writeData(reset);
  } else {
    writeData(four_way->makeFourWayCommand(0x35, four_way->connected_motor));
  }
}

void Widget::on_loadBinary_clicked() { loadBinFile(); }

void Widget::on_writeBinary_clicked() {
  if (four_way->ESC_connected == false) {
    ui->StatusLabel->setText("NOT CONNECTED");
    return;
  }

  QByteArray line;
  QString loadError;
  if (!loadFirmwareImage(line, loadError)) {
    ui->StatusLabel->setText(loadError);
    ui->escStatusLabel->setText("Firmware validation failed");
    QMessageBox::warning(this, tr("Firmware validation failed"), loadError);
    return;
  }

  ui->escStatusLabel->setText("Preparing flash: preserving settings");
  ui->escStatusLabel->repaint();
  ui->progressBar->setFormat("%p%");
  ui->progressBar->setValue(0);
  // Read the connected ESC, not the UI cache: blank/old settings can cause
  // connectMotor() to return before populating eeprom_buffer.
  QByteArray savedEeprom;
  if (!readEepromImage(savedEeprom)) {
    ui->escStatusLabel->setText("Unable to read EEPROM before flashing");
    return;
  }
  const uint8_t settingsVersion = (uint8_t)savedEeprom.at(1);
  const uint8_t bootloaderVersion = (uint8_t)savedEeprom.at(2);
  const bool needsDefaults = (uint8_t)savedEeprom.at(0) == 0xff ||
                             settingsVersion == 0xff || settingsVersion < 3 ||
                             bootloaderVersion == 0 || bootloaderVersion == 0xff;
  QByteArray safetyEeprom = savedEeprom;
  safetyEeprom[0] = 0x00;
  if (!writeEepromImage(safetyEeprom)) {
    ui->escStatusLabel->setText("Unable to set safety bit");
    return;
  }
  ui->escStatusLabel->setText("WRITE EEPROM SUCCESSFUL");

  const int chunk_size = four_way->direct ? 128 : 256;
  const int sizeofBin = line.size();
  ui->progressBar->setValue(0);
  for (int offset = 0; offset < sizeofBin; offset += chunk_size) {
    QByteArray chunk = line.mid(offset, chunk_size);
    const int logicalSize = chunk.size();
    while ((chunk.size() & 7) != 0)
      chunk.append((char)0xff);

    const uint16_t chunkAddr = four_way->firmwareChunkAddress((uint32_t)offset);
    bool writeOk = false;
    for (int attempt = 0; attempt <= 8 && !writeOk; attempt++) {
      four_way->ack_required = true;
      four_way->ack_type = BAD_ACK;
      if (four_way->direct) {
        writeOk = sendDirect(chunk, chunk.size(), chunkAddr);
      } else {
        writeData(four_way->makeFourWayWriteCommand(chunk, chunk.size(),
                                                    chunkAddr));
        m_serial->waitForBytesWritten(200);
        while (m_serial->waitForReadyRead(200)) {
        }
        readData();
        writeOk = !four_way->ack_required && four_way->ack_type == ACK_OK;
      }
    }
    if (!writeOk) {
      ui->escStatusLabel_2->setText("FLASH FAILURE");
      return;
    }

    const int completed = offset + logicalSize;
    ui->progressBar->setValue((int)((int64_t)completed * 99 / sizeofBin));
    QApplication::processEvents();
  }

  ui->escStatusLabel->setText(needsDefaults ? "Writing default settings"
                                           : "Restoring settings");
  ui->escStatusLabel->repaint();
  if (needsDefaults) {
    savedEeprom.replace(0, 48,
                       QByteArray(reinterpret_cast<const char *>(air_starteeprom), 48));
  }
  savedEeprom[0] = 0x01;
  if (!writeEepromImage(savedEeprom)) {
    ui->escStatusLabel->setText("EEPROM RESTORE FAILED");
    return;
  }
  *eeprom_buffer = savedEeprom.left(48);
  ui->escStatusLabel->setText("WRITE EEPROM SUCCESSFUL");
  ui->escStatusLabel_2->setText("FLASH PROGRAMMED");
  ui->progressBar->setValue(100);
  if (needsDefaults || four_way->direct)
    resetESC();
}

bool Widget::getMusic() {
  music_buffer->clear();
  musicBufferFull = false;
  four_way->ack_required = true;
  if (four_way->direct) {
    QByteArray music;
    if (!readDirectRegion(four_way->tuneAddress(), 128, music))
      return false;
    if ((uint8_t)music.at(0) == 0xFF) {
      musicBufferFull = false;
    } else {
      musicBufferFull = true;
    }
    *music_buffer = music;
  } else {
    input_buffer->clear();
    while (four_way->ack_required) {
      writeData(
          four_way->makeFourWayReadCommand(128, four_way->tuneAddress()));
      m_serial->waitForBytesWritten(500);
      while (m_serial->waitForReadyRead(1000)) {
      }

      readData();
    }
    if (input_buffer->size() != 128)
      return false;
    if ((uint8_t)input_buffer->at(0) == 0xFF) {
      musicBufferFull = false;
    } else {
      for (int i = 0; i < 128; i++) {
        music_buffer->append(input_buffer->at(i));
      }
      musicBufferFull = true;
    }
  }
  return true;
}

bool Widget::writeMusic() {
  if (!musicBufferFull || music_buffer->size() < 128)
    return false;

  const QByteArray musicBufferOut = music_buffer->left(128);
  if (!writeEepromPreserving(48, musicBufferOut))
    return false;
  ui->escStatusLabel->setText("WRITE EEPROM + SUCCESSFUL");
  return true;
}

bool Widget::verifyFirmwareImage(const QByteArray &image, QString &error) {
  error.clear();
  ui->progressBar->setFormat("%p%");
  ui->progressBar->setValue(0);
  const int binSize = image.size();
  for (int offset = 0; offset < binSize; offset += 128) {
    const int amount = qMin(128, binSize - offset);
    QByteArray actual;
    if (four_way->direct) {
      if (!readDirectRegion(four_way->firmwareChunkAddress(offset), amount,
                            actual)) {
        error = "Flash verification read failed";
        return false;
      }
    } else {
      retries = 0;
      four_way->ack_required = true;
      while (four_way->ack_required && retries++ <= max_retries) {
        input_buffer->clear();
        writeData(four_way->makeFourWayReadCommand(
            amount, four_way->firmwareChunkAddress(offset)));
        m_serial->waitForBytesWritten(500);
        while (m_serial->waitForReadyRead(500)) {
        }
        readData();
      }
      if (four_way->ack_required || input_buffer->size() != amount) {
        error = "Flash verification read failed";
        return false;
      }
      actual = *input_buffer;
    }
    if (actual != image.mid(offset, amount)) {
      error = "Data error in flash memory";
      return false;
    }
    ui->progressBar->setValue(
        (int)((int64_t)(offset + amount) * 100 / binSize));
    QApplication::processEvents();
  }
  return true;
}

void Widget::on_VerifyFlash_clicked() {
  QByteArray line;
  QString error;
  if (!loadFirmwareImage(line, error) ||
      !verifyFirmwareImage(line, error)) {
    ui->StatusLabel->setText(error);
    return;
  }
  ui->StatusLabel->setText("Flash verification successful");
}

void Widget::endTimer() {
  timerdone = true;
  if (connectMotor(four_way->connected_motor)) {
    ui->escStatusLabel->setText("M1:Connected: Settings read OK ");
    return;
  } else {
    ui->escStatusLabel->setText("M1:Did not connect - retrying ");
    ui->StatusLabel->setText("Connecting");
  }
  if (connectMotor(four_way->connected_motor)) {
    ui->escStatusLabel->setText("M1:Connected: Settings read OK ");
  } else {
    ui->escStatusLabel->setText("M1:Did not connect");
  }
}

// thin wrappers over the shared FourWayIF address logic (see fourwayif.cpp)
uint16_t Widget::eepromWriteAddress() { return four_way->eepromWriteAddress(); }
uint16_t Widget::eepromReadAddress() { return four_way->eepromReadAddress(); }
uint16_t Widget::filenameReadAddress() { return four_way->filenameReadAddress(); }

bool Widget::connectMotor(uint8_t motor) {
  uint16_t buffer_length = 48;

  ui->escStatusLabel->setText("Connecting to ESC...");
  ui->escStatusLabel_2->setText("Connecting to ESC...");
  QApplication::processEvents();

  four_way->resetDeviceState();
  four_way->ack_required = true;
  retries = 0;
  //   while(four_way->ack_required){
  if (four_way->direct) {
    uint8_t init[21] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                        0, 0x0D, 'B', 'L', 'H', 'e', 'l', 'i', 0xF4, 0x7D};
    QByteArray BootInit;
    for (int i = 0; i < 21; i++) {
      BootInit.append(init[i]);
    }
    writeData(BootInit);
    m_serial->waitForBytesWritten(500);
    while (m_serial->waitForReadyRead(500)) {
    }
    readInitData();
    if (four_way->ESC_connected == false) {
      qInfo("not connected");
      ui->escStatusLabel->setText("Can Not Connect");
      ui->escStatusLabel_2->setText("Can Not Connect");
      return false;
    }

    /*
      v3 magic-devinfo read in direct mode. Without this, devinfo_v3
      stays disabled and firmwareChunkAddress() falls back to the
      flashcode-derived firmware_start, which is wrong for v3 CAN
      builds (e.g. G431 CAN at 0x4000). Older bootloaders reject the
      read; we just leave devinfo_v3.enabled == false in that case.
     */
    QByteArray devinfoBlock;
    if (readDirectRegion(ADDRESS_MAGIC_DEVINFO, 64, devinfoBlock))
      four_way->parseDevinfoBlock(devinfoBlock);

    if (!four_way->addressLayoutUsable()) {
      ui->escStatusLabel->setText("Unsupported ESC address layout");
      ui->escStatusLabel_2->setText("V3 bootloader required");
      four_way->ESC_connected = false;
      return false;
    }

    // DroneCAN firmware stores its file name near the application rather than
    // immediately before EEPROM. Read the two regions independently.
    QByteArray fileNameData;
    QByteArray eepromData;
    if (!readDirectRegion(filenameReadAddress(), 32, fileNameData) ||
        !readDirectRegion(eepromReadAddress(), buffer_length, eepromData)) {
      return false;
    }
    *input_buffer = fileNameData + eepromData;
    hideESCSettings(false);
    hideEEPROMSettings(false);
    ui->sendFirstEEPROM->setHidden(false);

  } else {
    four_way->ack_required = true;
    writeData(four_way->makeFourWayCommand(0x37, motor));
    m_serial->waitForBytesWritten(200);
    while (m_serial->waitForReadyRead(200)) {
    }
    readData();

    if (four_way->ESC_connected == false) {
      qInfo("not connected");
      ui->escStatusLabel->setText("Can Not Connect");
      ui->escStatusLabel_2->setText("Can Not Connect");
      return false;
    }

    // The 4-way InitFlash reply only carries a short signature, so fetch the
    // full deviceInfo (protocol version + firmware start) via the magic read.
    // Older bootloaders reject this read and keep flash-size-code defaults.
    four_way->ack_required = true;
    writeData(four_way->makeFourWayReadCommand(64, ADDRESS_MAGIC_DEVINFO));
    m_serial->waitForBytesWritten(300);
    while (m_serial->waitForReadyRead(300)) {
    }
    input_buffer->clear();
    readData();
    if (!four_way->ack_required)
      four_way->parseDevinfoBlock(*input_buffer);

    if (!four_way->addressLayoutUsable()) {
      ui->escStatusLabel->setText("Unsupported ESC address layout");
      ui->escStatusLabel_2->setText("V3 bootloader required");
      four_way->ESC_connected = false;
      return false;
    }

    auto readFourWayRegion = [&](uint16_t address, int size, QByteArray &out) {
      four_way->ack_required = true;
      retries = 0;
      while (four_way->ack_required) {
        writeData(four_way->makeFourWayReadCommand(size, address));
        m_serial->waitForBytesWritten(300);
        while (m_serial->waitForReadyRead(300)) {
        }
        readData();
        if (++retries > max_retries / 4) {
          return false;
        }
      }
      out = *input_buffer;
      return out.size() == size;
    };

    QByteArray fileNameData;
    QByteArray eepromData;
    if (!readFourWayRegion(filenameReadAddress(), 32, fileNameData) ||
        !readFourWayRegion(eepromReadAddress(), buffer_length, eepromData)) {
      return false;
    }
    *input_buffer = fileNameData + eepromData;
  }

  QString name;  // 2 bytes
  name.append(QChar(input_buffer->at(0)));
  name.append(QChar(input_buffer->at(1)));
  name.append(QChar(input_buffer->at(2)));
  name.append(QChar(input_buffer->at(3)));
  name.append(QChar(input_buffer->at(4)));
  name.append(QChar(input_buffer->at(5)));
  name.append(QChar(input_buffer->at(6)));
  name.append(QChar(input_buffer->at(7)));
  name.append(QChar(input_buffer->at(8)));
  name.append(QChar(input_buffer->at(9)));
  name.append(QChar(input_buffer->at(10)));
  name.append(QChar(input_buffer->at(11)));
  name.append(QChar(input_buffer->at(12)));
  name.append(QChar(input_buffer->at(13)));
  name.append(QChar(input_buffer->at(14)));
  ui->FirmwareNameLabel->setText(name);

  input_buffer->remove(0, 32);
  qInfo("inputBUFFERAT0 : %d ", input_buffer->at(0));

  // return false;
  if ((input_buffer->at(0) == (char)0xFF)) {
    eeprom_buffer->clear();
    ui->eepromFrame->setHidden(true);
    ui->inputservoFrame->setHidden(true);
    ui->flashFourwayFrame->setHidden(false);
    ui->escStatusLabel->setText("Connected - Please flash firmware");
    ui->escStatusLabel_2->setText("Connected - Please flash firmware");
    QMessageBox::information(
        this, tr("Blank ESC"),
        tr("No firmware settings found. Select a firmware file under the Flash "
           "tab and click Flash Firmware. Default settings will be written "
           "after flashing completes."));
    return false;
  }
  if ((input_buffer->at(0) == (char)0x01)) {
    if ((input_buffer->at(1) == (char)0xFF) ||
        (input_buffer->at(2) ==
         (char)0x00)) {      // if eeprom version is 0xff it means boot bit is set
                             // but no defaults have been sent
      QMessageBox::warning(  // also if bootloader version is 00 it means it has
                             // been written
          this, tr("Application Name"),
          tr("No settings found use 'Send default EEPROM' under FLASH tab"));
      ui->eepromFrame->setHidden(true);
      ui->inputservoFrame->setHidden(true);
      ui->flashFourwayFrame->setHidden(false);
      ui->escStatusLabel_2->setText("Connected - No EEprom");
      ui->escStatusLabel->setText("Connected - No EEprom");
      return false;
    }
    if ((input_buffer->at(1) <
         (char)0x03)) {      // if eeprom version is 0xff it means boot bit is set
                             // but no defaults have been sent
      QMessageBox::warning(  // also if bootloader version is 00 it means it has
                             // been written
          this, tr("Application Name"),
          tr("Outdated firmware detected 'This config tool is for 2.19 or higher"));
      //   ui->sendFirstEEPROM->setHidden(true);
      ui->crawler_default_button->setHidden(true);
      ui->eepromFrame->setHidden(true);
      ui->inputservoFrame->setHidden(true);
      ui->flashFourwayFrame->setHidden(false);
      ui->escStatusLabel_2->setText("Connected - Firmware Update Required");
      ui->escStatusLabel->setText("Connected - Firmware Update Required");
      return false;
    }

    applyBufferToUi(*input_buffer);

    QString version = "FW Rev:";
    QString major = QString::number((uint8_t)input_buffer->at(3));
    QString minor = QString::number((uint8_t)input_buffer->at(4));
    version.append(major);
    version.append(".");
    version.append(minor);
    ui->FirmwareVerionsLabel->setText(version);

    QChar charas = input_buffer->at(18);
    int output = charas.toLatin1();

    qInfo(" output integer %i", output);
    eeprom_buffer->clear();
    // eeprom_buffer = input_buffer;
    for (int i = 0; i < buffer_length; i++) {
      eeprom_buffer->append(input_buffer->at(i));
    }
    ui->escStatusLabel_2->setText("Connected");
    if (!getMusic()) {
      ui->escStatusLabel->setText("Unable to read tune data");
      return false;
    }
    return true;

  } else {
    QMessageBox::warning(  // no settings area found
        this, tr("Application Name"),
        tr("No Firmware found 'Please flash latest AM32 firmware"));

    ui->eepromFrame->setHidden(true);
    ui->inputservoFrame->setHidden(true);
    // ui->sendFirstEEPROM->setHidden(true);
    ui->crawler_default_button->setHidden(true);
    ui->flashFourwayFrame->setHidden(false);
    ui->biDirectionCheckbox->setChecked(false);
    ui->rvCheckBox->setChecked(false);
    ui->sinCheckBox->setChecked(false);
    ui->escStatusLabel_2->setText("Connected - No EEprom");
    ui->escStatusLabel->setText("Connected - No EEprom");
    for (int i = 0; i < 48; i++) {
      eeprom_buffer->append(char(0));
    }
    return false;
  }
}

void Widget::allup() {
  ui->initMotor1->setDown(false);
  ui->initMotor1_2->setDown(false);
  ui->initMotor1_3->setDown(false);
  ui->initMotor1->setFlat(false);
  ui->initMotor2->setFlat(false);
  ui->initMotor3->setFlat(false);
  ui->initMotor4->setFlat(false);
  ui->initMotor1_2->setFlat(false);
  ui->initMotor2_2->setFlat(false);
  ui->initMotor3_2->setFlat(false);
  ui->initMotor4_2->setFlat(false);
  ui->initMotor1_3->setFlat(false);
  ui->initMotor2_3->setFlat(false);
  ui->initMotor3_3->setFlat(false);
  ui->initMotor4_3->setFlat(false);
}

void Widget::showSingleMotor(bool tf) {
  ui->initMotor2->setHidden(tf);
  ui->initMotor3->setHidden(tf);
  ui->initMotor4->setHidden(tf);

  ui->initMotor2_2->setHidden(tf);
  ui->initMotor3_2->setHidden(tf);
  ui->initMotor4_2->setHidden(tf);

  ui->initMotor2_3->setHidden(tf);
  ui->initMotor3_3->setHidden(tf);
  ui->initMotor4_3->setHidden(tf);

  ui->initMotor2_4->setHidden(tf);
  ui->initMotor3_4->setHidden(tf);
  ui->initMotor4_4->setHidden(tf);
}

void Widget::on_initMotor1_clicked() {
  allup();
  if (four_way->direct) {
    ui->initMotor1->setDown(true);
    ui->initMotor1_2->setDown(true);
    ui->initMotor1_3->setDown(true);
  } else {
    ui->initMotor1->setFlat(true);
    ui->initMotor1_2->setFlat(true);
    ui->initMotor1_3->setFlat(true);
  }
  ui->MotorLabel->setText("M1:");
  // timerdone = false;
  // QTimer::singleShot(1200, this, &Widget::endTimer);
  // four_way->connected_motor = 0x00;

  if (connectMotor(0x00)) {
    ui->escStatusLabel->setText("M1:Connected: Settings read OK ");
    four_way->connected_motor = 0x00;
    return;
  } else {
    ui->escStatusLabel->setText("M1:Did not connect - retrying ");
    ui->StatusLabel->setText("Connecting");
  }
  if (connectMotor(0x00)) {
    ui->escStatusLabel->setText("M1:Connected: Settings read OK ");
    four_way->connected_motor = 0x00;
  } else {
    ui->escStatusLabel->setText("M1:Did not connect");
  }
  //  four_way->ack_required = true;
  //  writeData(four_way->makeFourWayCommand(0x37, 0x00));
  //  m_serial->waitForBytesWritten(200);
  //  while (m_serial->waitForReadyRead(100)) {
  //  }
}

void Widget::on_initMotor2_clicked() {
  allup();
  ui->initMotor2->setFlat(true);
  ui->initMotor2_2->setFlat(true);
  ui->initMotor2_3->setFlat(true);
  ui->MotorLabel->setText("M2:");
  if (connectMotor(0x01)) {
    ui->escStatusLabel->setText("M2:Connected: Settings read OK ");
    four_way->connected_motor = 0x01;
    return;
  } else {
    ui->escStatusLabel->setText("M2:Did not connect - retrying ");
    ui->StatusLabel->setText("Connecting");
  }
  if (connectMotor(0x01)) {
    ui->escStatusLabel->setText("M2:Connected: Settings read OK ");
    four_way->connected_motor = 0x01;
  } else {
    ui->escStatusLabel->setText("M2:Did not connect");
  }
  //  timerdone = false;
  //  QTimer::singleShot(1200, this, &Widget::endTimer);
  //  four_way->connected_motor = 0x01;
  //  four_way->ack_required = true;
  //  writeData(four_way->makeFourWayCommand(0x37, 0x01));
  //  m_serial->waitForBytesWritten(200);
  //  while (m_serial->waitForReadyRead(100)) {
  //  }
}

void Widget::on_initMotor3_clicked() {
  allup();
  ui->initMotor3->setFlat(true);
  ui->initMotor3_2->setFlat(true);
  ui->initMotor3_3->setFlat(true);
  ui->MotorLabel->setText("M3:");
  if (connectMotor(0x02)) {
    ui->escStatusLabel->setText("M3:Connected: Settings read OK ");
    four_way->connected_motor = 0x02;
    return;
  } else {
    ui->escStatusLabel->setText("M3:Did not connect - retrying ");

    ui->StatusLabel->setText("Connecting");
  }
  if (connectMotor(0x02)) {
    ui->escStatusLabel->setText("M3:Connected: Settings read OK ");
    four_way->connected_motor = 0x02;
  } else {
    ui->escStatusLabel->setText("M3:Did not connect");
  }
  //  timerdone = false;
  //  QTimer::singleShot(1200, this, &Widget::endTimer);
  //  four_way->connected_motor = 0x02;
  //  four_way->ack_required = true;
  //  writeData(four_way->makeFourWayCommand(0x37, 0x02));
  //  m_serial->waitForBytesWritten(200);
  //  while (m_serial->waitForReadyRead(100)) {
  //  }
}

void Widget::on_initMotor4_clicked() {
  allup();
  ui->initMotor4->setFlat(true);
  ui->initMotor4_2->setFlat(true);
  ui->initMotor4_3->setFlat(true);
  ui->MotorLabel->setText("M4:");
  if (connectMotor(0x03)) {
    ui->escStatusLabel->setText("M4:Connected: Settings read OK ");
    four_way->connected_motor = 0x03;
    return;
  } else {
    ui->escStatusLabel->setText("M4:Did not connect - retrying ");
    ui->StatusLabel->setText("Connecting");
  }

  if (connectMotor(0x03)) {
    ui->escStatusLabel->setText("M4:Connected: Settings read OK ");
    four_way->connected_motor = 0x03;
  } else {
    ui->escStatusLabel->setText("M4:Did not connect");
  }
  //  timerdone = false;
  //  QTimer::singleShot(1200, this, &Widget::endTimer);
  //  four_way->connected_motor = 0x03;
  //  four_way->ack_required = true;
  //  writeData(four_way->makeFourWayCommand(0x37, 0x03));
  //  m_serial->waitForBytesWritten(200);
  //  while (m_serial->waitForReadyRead(100)) {
  //  }
}

bool Widget::sendDirect(const QByteArray sendbuffer, uint16_t buffer_size,
                        uint16_t address) {
  four_way->ack_required = true;
  four_way->ack_type = BAD_ACK;

  QByteArray reply = directReply(RL->setAddress(address), 1);
  if (reply.size() != 1 || (uint8_t)reply[0] != 0x30)
    return false;

  // SET_BUFFER has no bootloader reply. Drain an optional adapter echo before
  // sending the separately CRC-protected payload.
  m_serial->readAll();
  writeData(RL->setBufferSize(buffer_size));
  m_serial->waitForBytesWritten(20);
  while (m_serial->waitForReadyRead(20)) {
  }
  m_serial->readAll();

  reply = directReply(RL->sendBuffer(sendbuffer), 1, 75, 2000);
  if (reply.size() != 1 || (uint8_t)reply[0] != 0x30)
    return false;

  reply = directReply(RL->writeFlash(), 1, 100, 3000);
  if (reply.size() != 1 || (uint8_t)reply[0] != 0x30)
    return false;

  four_way->ack_required = false;
  four_way->ack_type = ACK_OK;
  return true;
}

void Widget::on_writeEEPROM_2_clicked() { on_writeEEPROM_clicked(); }

void Widget::on_writeEEPROM_clicked() {
  QByteArray eeprom_out = buildBufferFromUi(*eeprom_buffer);
  if (writeEepromPreserving(0, eeprom_out)) {
    ui->escStatusLabel->setText("WRITE EEPROM SUCCESSFUL");
  } else {
    ui->escStatusLabel->setText("WRITE EEPROM FAILED");
  }
}

void Widget::hide4wayButtons(bool b) {
  ui->fourWayFrame->setHidden(b);
  ui->connectFrameInputPage->setHidden(b);
  ui->flashMotorsFrame->setHidden(b);
  // ui->tunesFrame->setHidden(b);
  //   ui->flashFourwayFrame->setHidden(b);
}

void Widget::hideESCSettings(bool b) {
  // ui->flashFourwayFrame->setHidden(b);
  //  qInfo(" slot working");
}

void Widget::hideEEPROMSettings(bool b) {
  ui->eepromFrame->setHidden(b);
  ui->inputservoFrame->setHidden(b);
  ui->flashFourwayFrame->setHidden(b);
  ui->MusicTextEdit->setHidden(b);
  ui->uploadMusic->setHidden(b);
  ui->tunesFrame->setHidden(b);

  //  qInfo(" slot working");
}

bool Widget::sendFirstEeprom(uint8_t eeprom_type) {
  QByteArray eeprom_out;
  if (eeprom_type == 0) {
    for (int i = 0; i < 48; i++) {
      eeprom_out.append((char)air_starteeprom[i]);
    }
  }
  if (eeprom_type == 1) {
    for (int i = 0; i < 48; i++) {
      eeprom_out.append((char)crawler_starteeprom[i]);
    }
  }
  const bool success = writeEepromPreserving(0, eeprom_out);
  if (success) {
    ui->escStatusLabel->setText("WRITE DEFAULT SUCCESS");
  } else {
    ui->escStatusLabel->setText("WRITE DEFAULT FAILED");
  }
  ui->eepromFrame->setHidden(true);
  ui->inputservoFrame->setHidden(true);
  return success;
}
void Widget::on_sendFirstEEPROM_clicked() {
  sendFirstEeprom(0);
  // resetESC();////////////////////////////////////////////////////////////////////////////////////////////////////////debug!!
}

void Widget::on_devSettings_stateChanged(int arg1) {
  if (arg1 == 0) {
    // ui->devFrame->setHidden(true);
  } else {
    //  ui->devFrame->setHidden(false);
  }
}

void Widget::on_endPassthrough_clicked() {
  hide4wayButtons(true);
  hideESCSettings(true);
  hideEEPROMSettings(true);
  writeData(four_way->makeFourWayCommand(0x34, 0x00));
  parseMSPMessage = true;
  four_way->passthrough_started = false;
}

void Widget::on_checkBox_stateChanged(int arg1) {
  if (ui->checkBox->isChecked()) {
    writeData(four_way->makeFourWayCommand(0x34, 0x00));  // get msp throttle
    m_serial->waitForBytesWritten(200);
    while (m_serial->waitForReadyRead(200)) {
    }
    readData();
    //    parseMSPMessage = true;
    four_way->passthrough_started = false;
    hideEEPROMSettings(true);
    four_way->ESC_connected = false;
    ui->escStatusLabel->setText("Disconnected - Disable MSP motor control");
    ui->escStatusLabel_2->setText("Disconnected");
    //    parseMSPMessage = true;
    four_way->ack_required = false;

    QByteArray passthroughenable2;
    if (four_way->direct == false) {
      //            send_mspCommand(0x68,passthroughenable2);
      //            m_serial->waitForBytesWritten(200);
      //            while (m_serial->waitForReadyRead(200)){

      //            }
      //            readData();
    }

    //        if(four_way->direct == false){
    //            m_serial->clear();
    //            send_mspCommand(0x63,0x00);      // get motor values from
    //            flight controller m_serial->waitForBytesWritten(100); while
    //            (m_serial->waitForReadyRead(100)){

    //            }
    //            QByteArray data = m_serial->readAll();
    //            qInfo("size of data : %d ", data.size());
    //            QByteArray data_hex_string = data.toHex();
    //            if(data.size() == 31){
    //            if(data[9] == char(0x24) && data[11] == char(0x3e)){
    //              motor1throttle =  (uint8_t)data[16] |
    //              (uint8_t(data[15])<<8); qInfo("Throttle : %d ",
    //              motor1throttle);
    //              ui->horizontalSlider->setValue(motor1throttle);
    //              ui->m1MSPSlider->setValue(motor1throttle);
    //              ui->m2MSPSlider->setValue(motor1throttle);
    //              ui->m3MSPSlider->setValue(motor1throttle);
    //              ui->m4MSPSlider->setValue(motor1throttle);
    //            }
    //            }
    //            ui->horizontalSlider->setValue(motor1throttle);
    //            ui->m1MSPSlider->setValue(motor1throttle);
    //            ui->m2MSPSlider->setValue(motor1throttle);
    //            ui->m3MSPSlider->setValue(motor1throttle);
    //            ui->m4MSPSlider->setValue(motor1throttle);
    //           }
  } else {
    QByteArray passthroughenable2;  // payload  empty here
    ui->horizontalSlider->setValue(0);
    ui->m1MSPSlider->setValue(0);
    ui->m2MSPSlider->setValue(0);
    ui->m3MSPSlider->setValue(0);
    ui->m4MSPSlider->setValue(0);
    sendMSPThrottle();
    m_serial->waitForBytesWritten(200);

    parseMSPMessage = false;
    send_mspCommand(0xf5, passthroughenable2);
    ui->escStatusLabel->setText("Disconnected - Select Motor");
    ui->escStatusLabel_2->setText("Disconnected");
    four_way->passthrough_started = true;
  }
}

void Widget::on_initMotor1_2_clicked() { on_initMotor1_clicked(); }

void Widget::on_initMotor2_2_clicked() { on_initMotor2_clicked(); }

void Widget::on_initMotor3_2_clicked() { on_initMotor3_clicked(); }

void Widget::on_initMotor4_2_clicked() { on_initMotor4_clicked(); }

void Widget::on_startupPowerSlider_valueChanged(int value) {
  ui->startupPowerLCD->display(value);
}

void Widget::on_timingAdvanceSlider_valueChanged(int value) {
  ui->timingAdvanceLCD->display((value - 10) * .9375);
}

void Widget::on_pwmFreqSlider_valueChanged(int value) {
  ui->pwmFreqLCD->display(value);
}

void Widget::on_motorKVSlider_valueChanged(int value) {
  ui->motorKVLCD->display((value * 40) + 20);
}

void Widget::on_motorPolesSlider_valueChanged(int value) {
  ui->motorPolesLCD->display(value);
}

void Widget::on_beepVolumeSlider_valueChanged(int value) {
  ui->beepVolumeLCD->display(value);
}

void Widget::on_dragBrakeSlider_valueChanged(int value) {
  ui->dragBrakeLCD->display(value);
}

void Widget::on_sineStartupSlider_valueChanged(int value) {
  ui->sineRangeLCD->display(value);
}

void Widget::on_sineModePowerSlider_valueChanged(int value) {
  ui->sineLcd->display(value);
}

void Widget::on_runningBrakeStrength_valueChanged(int value) {
  ui->runningBrakeLcd->display(value);
}

void Widget::on_temperatureSlider_valueChanged(int value) {
  ui->temperatureLineEdit->setText(QString::number(value));
  if (value > 140) {
    ui->temperatureLineEdit->setText("Disable");
  }
}

void Widget::on_currentSlider_valueChanged(int value) {
  ui->currentLineEdit->setText(QString::number(value * 2));
  if (value > 100) {
    ui->currentLineEdit->setText("Disable");
  }
}

void Widget::on_varPWMCheckBox_stateChanged(int arg1) {
  if (ui->varPWMCheckBox->isChecked()) {
    ui->pwmFreqSlider->setEnabled(false);
  } else {
    ui->pwmFreqSlider->setEnabled(true);
  }
}

void Widget::sendMSPThrottle() {
  uint16_t m1throttle = ui->m1throttle->text().toInt();
  uint16_t m2throttle = ui->m2throttle->text().toInt();
  uint16_t m3throttle = ui->m3throttle->text().toInt();
  uint16_t m4throttle = ui->m4throttle->text().toInt();
  //  char highByteThrottle = (m1throttle >> 8) & 0xff;
  //  char lowByteThrottle = m1throttle & 0xff;
  QByteArray sliderThrottle;

  sliderThrottle.append((char)m1throttle & 0xff);         // motor 1
  sliderThrottle.append((char)(m1throttle >> 8) & 0xff);  //
  sliderThrottle.append((char)m2throttle & 0xff);         // motor 2
  sliderThrottle.append((char)(m2throttle >> 8) & 0xff);
  sliderThrottle.append((char)m3throttle & 0xff);
  sliderThrottle.append((char)(m3throttle >> 8) & 0xff);
  sliderThrottle.append((char)m4throttle & 0xff);
  sliderThrottle.append((char)(m4throttle >> 8) & 0xff);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);
  sliderThrottle.append((char)0x00);

  if (ui->checkBox->isChecked()) {
    send_mspCommand(0xd6, sliderThrottle);
  }
}
void Widget::on_m1MSPSlider_valueChanged(int value) {
  QString s = QString::number(value);
  ui->m1throttle->setText(s);
  sendMSPThrottle();
}

void Widget::on_m2MSPSlider_valueChanged(int value) {
  QString s = QString::number(value);
  ui->m2throttle->setText(s);
  sendMSPThrottle();
}

void Widget::on_m3MSPSlider_valueChanged(int value) {
  QString s = QString::number(value);
  ui->m3throttle->setText(s);
  sendMSPThrottle();
}

void Widget::on_m4MSPSlider_valueChanged(int value) {
  QString s = QString::number(value);
  ui->m4throttle->setText(s);
  sendMSPThrottle();
}

void Widget::on_ConnectedButton_clicked() {
  if (four_way->passthrough_started == true) {
    ui->ConnectedButton->setChecked(true);
  }
}

void Widget::on_lowThresholdLineEdit_editingFinished() {
  ui->servoLowSlider->setValue(
      (((ui->lowThresholdLineEdit->text()).toInt()) - 750) / 2);
}

void Widget::on_servoLowSlider_valueChanged(int value) {
  ui->lowThresholdLineEdit->setText(QString::number(value * 2 + 750));
}

void Widget::on_highThresholdLineEdit_editingFinished() {
  ui->servoHighSlider->setValue(
      (((ui->highThresholdLineEdit->text()).toInt()) - 1750) / 2);
}
void Widget::on_servoHighSlider_valueChanged(int value) {
  ui->highThresholdLineEdit->setText(QString::number((value * 2) + 1750));
}

void Widget::on_servoNeuralLineEdit_editingFinished() {
  ui->servoNeutralSlider->setValue(((ui->servoNeuralLineEdit->text()).toInt()) -
                                   1374);
}
void Widget::on_servoNeutralSlider_valueChanged(int value) {
  ui->servoNeuralLineEdit->setText(QString::number(value + 1374));
}

void Widget::on_servoDeadbandLineEdit_editingFinished() {
  ui->servoDeadBandSlider->setValue(
      (ui->servoDeadbandLineEdit->text()).toInt());
}
void Widget::on_servoDeadBandSlider_valueChanged(int value) {
  ui->servoDeadbandLineEdit->setText(QString::number(value));
}

void Widget::on_lowVoltageLineEdit_editingFinished() {
  ui->lowVoltageThresholdSlider->setValue(
      (ui->lowVoltageLineEdit->text().toInt() * 100));
}
void Widget::on_lowVoltageThresholdSlider_valueChanged(int value) {
  ui->lowVoltageLineEdit->setText(QString::number((float)(value + 250) / 100));
}

void Widget::on_initMotor1_3_clicked() { on_initMotor1_clicked(); }

void Widget::on_initMotor2_3_clicked() { on_initMotor2_clicked(); }

void Widget::on_initMotor3_3_clicked() { on_initMotor3_clicked(); }

void Widget::on_initMotor4_3_clicked() { on_initMotor4_clicked(); }

int Widget::getshift(int some_number)

{
  int pos = 1;
  // counting the position of first set bit
  for (int i = 0; i < 8; i++) {
    if (!(some_number & (1 << i)))
      pos++;
    else
      break;
  }
  return pos;
}

void Widget::on_uploadMusic_clicked() {
  QString music = ui->MusicTextEdit->toPlainText();
  uint8_t bytes[128];
  uint16_t gen_length = ui->genLengthSpinbox->value();
  uint16_t newbpm = (12 * 240) / gen_length;

  blheli32_to_bluejay_array(music, newbpm, bytes);

  // for( int i = 0; i < 128; i ++){
  //  qInfo(" output integer %i", bytes[i]+128);
  //  }

  QByteArray eeprom_music_out;
  uint16_t buffersize2 = 128;
  //  qInfo(" buffersize: %i", buffersize2);

  for (int i = 0; i < 48; i++) {
    eeprom_music_out.append((char)eeprom_buffer->at(i));
  }
  for (int i = 0; i < buffersize2; i++) {
    eeprom_music_out.append((char)bytes[i]);
  }
  eeprom_music_out[50] = (255 - (ui->genIntervalSpinbox->value()));
  while (eeprom_music_out.size() % 4 != 0)
    eeprom_music_out.append('\xFF');

  if (writeEepromPreserving(0, eeprom_music_out)) {
    ui->escStatusLabel->setText("WRITE DEFAULT SUCCESS");
  } else {
    ui->escStatusLabel->setText("WRITE DEFAULT FAILED");
  }
  ui->eepromFrame->setHidden(true);
  ui->inputservoFrame->setHidden(true);
}

void Widget::on_crawler_default_button_clicked() {
  if (sendFirstEeprom(1))
    resetESC();
}

void Widget::on_saveConfigButton_clicked() {
  QByteArray eeprom_out = buildBufferFromUi(*eeprom_buffer);

  QFileDialog::saveFileContent(eeprom_out, "am32_v3_config.bin");
  qInfo("file written");
  ui->configFileInfo->setText("Config File Saved");
}

void Widget::loadConfig() {
  QByteArray fileBuffer;
  uint16_t buffer_length = 48;
  if (firstOffline == true) {
    for (int i = 0; i < 48; i++) {
      fileBuffer.append(air_starteeprom[i]);
    }
    firstOffline = false;
    //   override = 0;
  } else {
    filename = QFileDialog::getOpenFileName(this, tr("Open File"),
                                            "c:", tr("All Files (*.bin)"));
    QFile inputFile(filename);
    inputFile.open(QIODevice::ReadOnly);
    if (inputFile.isOpen()) {
      fileBuffer = inputFile.readAll();
    }
  }
  if (fileBuffer.size() < 48) {  // dialog canceled, or file missing/too short
    return;
  }
  if ((fileBuffer.at(0) == (char)0x01)) {
    if ((fileBuffer.at(1) == (char)0xFF) ||
        (fileBuffer.at(2) ==
         (char)0x00)) {  // if eeprom version is 0xff it means boot bit is set
      // but no defaults have been sent
      QMessageBox::warning(  // also if bootloader version is 00 it means it has
                             // been written
          this, tr("Application Name"),
          tr("No settings found use 'Send default EEPROM' under FLASH tab"));
      ui->eepromFrame->setHidden(true);
      ui->inputservoFrame->setHidden(true);
      ui->flashFourwayFrame->setHidden(false);
      ui->escStatusLabel_2->setText("Connected - No EEprom");
      ui->escStatusLabel->setText("Connected - No EEprom");
      //    return false;
    }
    if ((fileBuffer.at(1) <
         (char)0x01)) {  // if eeprom version is 0xff it means boot bit is set
      // but no defaults have been sent
      QMessageBox::warning(  // also if bootloader version is 00 it means it has
                             // been written
          this, tr("Application Name"),
          tr("Outdated firmware detected 'Please update to lastest AM32 "
             "release"));
      //   ui->sendFirstEEPROM->setHidden(true);
      ui->crawler_default_button->setHidden(true);
      ui->eepromFrame->setHidden(true);
      ui->inputservoFrame->setHidden(true);
      ui->flashFourwayFrame->setHidden(false);
      ui->escStatusLabel_2->setText("Connected - Firmware Update Required");
      ui->escStatusLabel->setText("Connected - Firmware Update Required");
      //    return false;
    }

    applyBufferToUi(fileBuffer);

    QString name;  // 2 bytes
    //    name.append(QChar(fileBuffer.at(5)));
    //    name.append(QChar(fileBuffer.at(6)));
    //    name.append(QChar(fileBuffer.at(7)));
    //    name.append(QChar(fileBuffer.at(8)));
    //    name.append(QChar(fileBuffer.at(9)));
    //    name.append(QChar(fileBuffer.at(10)));
    //    name.append(QChar(fileBuffer.at(11)));
    //    name.append(QChar(fileBuffer.at(12)));
    //    name.append(QChar(fileBuffer.at(13)));
    //    name.append(QChar(fileBuffer.at(14)));
    //    name.append(QChar(fileBuffer.at(15)));
    //    name.append(QChar(fileBuffer.at(16)));
    ui->FirmwareNameLabel->setText(name);

    QString version = "FW Rev:";
    QString major = QString::number((uint8_t)fileBuffer.at(3));
    QString minor = QString::number((uint8_t)fileBuffer.at(4));
    version.append(major);
    version.append(".");
    version.append(minor);
    ui->FirmwareVerionsLabel->setText(version);

    QChar charas = fileBuffer.at(18);
    int output = charas.toLatin1();
    qInfo(" output integer %i", output);
    eeprom_buffer->clear();
    //     eeprom_buffer = fileBuffer;
    for (int i = 0; i < buffer_length; i++) {
      eeprom_buffer->append(fileBuffer.at(i));
    }

    ui->configFileInfo->setText("Config File:" + filename);
  }
}

void Widget::on_loadConfigButton_clicked() {
  loadConfig();
}

void Widget::on_OfflineCheckBox_stateChanged(int arg1) {
  if (ui->OfflineCheckBox->isChecked()) {
    hide4wayButtons(false);
    hideESCSettings(false);
    hideEEPROMSettings(false);
    if (ui->tabWidget->count() == 5) {
      ui->tabWidget->removeTab(4);
      ui->tabWidget->removeTab(2);
      ui->tabWidget->removeTab(1);
      showSingleMotor(true);
      firstOffline = true;
      loadConfig();
      ui->writeEEPROM->setHidden(true);
      ui->writeEEPROM_2->setHidden(true);
    }

  } else {
    hide4wayButtons(true);
    hideESCSettings(true);
    hideEEPROMSettings(true);
    ui->tabWidget->insertTab(2, ui->tab_2, "Flash");
    ui->tabWidget->insertTab(2, ui->tab_3, "Motor Control");
    showSingleMotor(false);
    ui->writeEEPROM->setHidden(false);
    ui->writeEEPROM_2->setHidden(false);
  }
}

void Widget::on_maxRocSlider_valueChanged(int value) {
  float dv = float(value);
  QString text = QString::number(dv / 10, 'f', 1);
  ui->rocLineEdit->setText(text);
}

void Widget::on_minDutySlider_valueChanged(int value) {
  float dv = float(value);
  QString text = QString::number(dv / 2, 'f', 1);
  ui->minDutyLineEdit->setText(text);
}

void Widget::on_activeBrakeSlider_valueChanged(int value) {
  QString text = QString::number(value);
  ui->activeBrakeLineEdit->setText(text);
}

void Widget::on_rocLineEdit_textEdited(const QString &arg1) {
}

void Widget::on_minDutyLineEdit_editingFinished() {
  QString arg1 = ui->minDutyLineEdit->text();
  if (arg1.toFloat() <= 25 && arg1.toFloat() >= 0) {
    ui->minDutySlider->setValue(arg1.toFloat() * 2);
  } else {
    qInfo("invalid input");
    ui->minDutySlider->setValue(0);
  }
}

void Widget::on_rocLineEdit_editingFinished() {
  QString arg1 = ui->rocLineEdit->text();
  if (arg1.toFloat() <= 20 && arg1.toFloat() > 0) {
    ui->maxRocSlider->setValue(arg1.toFloat() * 10);
  } else {
    qInfo("invalid input");
    ui->maxRocSlider->setValue(1);
  }
}

void Widget::on_activeBrakeLineEdit_editingFinished() {
  QString arg1 = ui->activeBrakeLineEdit->text();
  if (arg1.toInt() <= 10 && arg1.toInt() > 0) {
    ui->activeBrakeSlider->setValue(arg1.toInt());
  } else {
    qInfo("invalid input");
    ui->activeBrakeSlider->setValue(1);
  }
}

void Widget::on_lowVoltageCuttoffBox_stateChanged(int arg1) {
  if (ui->lowVoltageCuttoffBox->isChecked()) {
    ui->absoluteVotlageCheckbox->setEnabled(false);
  } else {
    ui->absoluteVotlageCheckbox->setEnabled(true);
  }
}

void Widget::on_absoluteVotlageCheckbox_stateChanged(int arg1) {
  if (ui->absoluteVotlageCheckbox->isChecked()) {
    ui->lowVoltageCuttoffBox->setEnabled(false);
  } else {
    ui->lowVoltageCuttoffBox->setEnabled(true);
  }
}

void Widget::on_brakecheckbox_stateChanged(int arg1) {
  if (ui->brakecheckbox->isChecked()) {
    ui->activeBrakeCheckbox->setEnabled(false);
    ui->dragBrakeSlider->setEnabled(true);
  } else {
    ui->activeBrakeCheckbox->setEnabled(true);
    ui->dragBrakeSlider->setEnabled(false);
  }
}

void Widget::on_activeBrakeCheckbox_stateChanged(int arg1) {
  if (ui->activeBrakeCheckbox->isChecked()) {
    ui->brakecheckbox->setEnabled(false);
    ui->activeBrakeSlider->setEnabled(true);
  } else {
    ui->brakecheckbox->setEnabled(true);
    ui->activeBrakeSlider->setEnabled(false);
  }
}

void Widget::on_absoluteVoltageSlider_valueChanged(int value) {
  QString text = QString::number(value * 0.5);
  ui->absoluateVoltageLineedit->setText(text);
}

void Widget::on_currentLimitPedit_editingFinished() {
  QString arg1 = ui->currentLimitPedit->text();
  if (arg1.toInt() <= 500 && arg1.toInt() >= 0) {
  } else {
    qInfo("invalid input");
    ui->currentLimitPedit->setText("100");
  }
}

void Widget::on_currentLimitDedit_editingFinished() {
  QString arg1 = ui->currentLimitDedit->text();
  if (arg1.toInt() <= 500 && arg1.toInt() >= 0) {
  } else {
    qInfo("invalid input");
    ui->currentLimitDedit->setText("100");
  }
}

void Widget::on_currentLimitIedit_editingFinished() {
  QString arg1 = ui->currentLimitIedit->text();
  if (arg1.toInt() <= 255 && arg1.toInt() >= 0) {
  } else {
    qInfo("invalid input");
    ui->currentLimitIedit->setText("0");
  }
}

// void Widget::on_uploadMusic_clicked()
// {

//   //  QString data = ui->musicLineEdit->text();

//     QString str = ui->MusicTextEdit->toPlainText();
//     QStringList parts = str.split(",", Qt::SkipEmptyParts);
//     uint8_t buffersize = parts.size();
//     uint nHex;
// bool Status2 = false;
//     QByteArray eeprom_music_out;
//         for (int i = 0; i < 48; i++) {
//             eeprom_music_out.append((char)eeprom_buffer->at(i));
//         }
//          for (int i = 0; i < buffersize; i++) {
//              qInfo(parts[i].toLatin1());
//              Status2 = false;
//              nHex = parts[i].toInt();
//     //         nHex = parts[i].toUInt(&Status2,16);
//              eeprom_music_out.append(nHex);
//             // qInfo(" output integer %i", nHex);
//          }
// qInfo(" buffersize: %i", buffersize);

// //qInfo(" eepromout: %i", eeprom_music_out[48]);
// //qInfo(" eepromout: %i", eeprom_music_out[49]);
// //qInfo(" eepromout: %i", eeprom_music_out[50]);
//     //    uint nHex = parts[1].toUInt(&Status2,16);

// //        qInfo(parts[0].toLatin1());
//   //      qInfo(parts[1].toLatin1());
//   //      qInfo(parts[2].toLatin1());
//   //      qInfo(parts[3].toLatin1());
//  //       qInfo(" output integer %i", nHex);
//   //      qInfo(" output integer %i", parts[2].toInt());
//   //      qInfo(" output integer %i", parts[3].toInt());
//  //       qInfo(" output integer %i", parts[4].toInt());
//   //      qInfo(" output integer %i", parts[5].toInt());

//     four_way->ack_required = true;

//     if (four_way->direct) {
//         sendDirect(eeprom_music_out, 48+buffersize, four_way->eeprom_address);
//     } else {
//         writeData(four_way->makeFourWayWriteCommand(eeprom_music_out, 48+buffersize,
//                                                     four_way->eeprom_address));
//         m_serial->waitForBytesWritten(1000);
//         while (m_serial->waitForReadyRead(1000)) {
//         }

//         readData();
//     }
//     if (four_way->ack_required == false) { // good ack received from esc
//         ui->escStatusLabel->setText("WRITE DEFAULT SUCCESS");
//     }
//     ui->eepromFrame->setHidden(true);
//     ui->inputservoFrame->setHidden(true);
// }

void Widget::on_initMotor1_4_clicked() { on_initMotor1_clicked(); }

void Widget::on_initMotor2_4_clicked() { on_initMotor2_clicked(); }

void Widget::on_initMotor3_4_clicked() { on_initMotor3_clicked(); }

void Widget::on_initMotor4_4_clicked() { on_initMotor4_clicked(); }
