# Зовнішні модулі (Out-of-Tree)

Зовнішні модулі забезпечують зручний механізм для розробників для керування/групування власних модулів, які вони хочуть додати до (або оновити в) прошивки PX4.Зовнішні модулі можуть використовувати ті ж самі включення, що й внутрішні модулі, і можуть взаємодіяти з внутрішніми модулями через uORB.

У цій темі пояснюється, як додати зовнішній модуль ("out of tree") до збірки PX4.

:::tip
Ми закликаємо вас внести ваші зміни до PX4, де це можливо!
:::

## Використання

Щоб створити зовнішній модуль:

- Створіть папку _зовнішнього каталогу_, щоб згрупувати зовнішні модулі:
  - Його можна знайти будь-де за межами дерева **PX4-Autopilot**.
  - Він повинен мати таку ж структуру, як **PX4-Autopilot** (тобто він повинен містити каталог з назвою **src**).
  - Пізніше ми звернемося до цього каталогу за допомогою `EXTERNAL_MODULES_LOCATION`.

- Скопіюйте існуючий модуль (наприклад, **examples/px4_simple_app**) до зовнішнього каталогу або безпосередньо створіть новий модуль.

- Перейменуйте модуль (включаючи `MODULE` у **CMakeLists.txt**) або видаліть його з існуючої конфігурації збірки _cmake_ PX4-Autopilot.
  Це щоб уникнути конфліктів з внутрішніми модулями.

- Додайте файл **CMakeLists.txt** у зовнішній каталозі з вмістом:

  ```cmake
  set(config_module_list_external
      modules/<new_module>
      PARENT_SCOPE
      )
  ```

- Додайте рядок `EXTERNAL` до `modules/<new_module>/CMakeLists.txt` у `px4_add_module()`, наприклад так:

  ```cmake
  px4_add_module(
  	MODULE modules__test_app
  	MAIN test_app
  	STACK_MAIN 2000
  	SRCS
  		px4_simple_app.c
  	DEPENDS
  		platforms__common
  	EXTERNAL
  	)
  ```

## Визначення повідомлень поза деревами uORB

Повідомлення uORB також можна визначати поза деревом. Для цього має існувати папка `$EXTERNAL_MODULES_LOCATION/msg`.

- Розмістіть усі нові визначення повідомлень у каталозі `$EXTERNAL_MODULES_LOCATION/msg`.
  Формат цих нових визначень повідомлень поза деревом такий самий, як і для будь-якого іншого [визначення повідомлень uORB](../middleware/uorb.md#adding-a-new-topic).
- Додати файл `$EXTERNAL_MODULES_LOCATION/msg/CMakeLists.txt` з змістом:

  ```cmake
  set(config_msg_list_external
      <message1>.msg
      <message2>.msg
      <message3>.msg
      PARENT_SCOPE
      )
  ```

  Нове повідомлення uORB можна використовувати як будь-яке інше повідомлення uORB, як описано `тут`.

Поза деревом повідомлень uORB будуть створені в тих же місцях, що й звичайні повідомлення uORB.
Заголовки тем uORB генеруються в `<build_dir>/uORB/topics/`, а вихідні файли повідомлень – створено в `<build_dir>/msg/topics_sources/`.

The new uORB messages can be used like any other uORB message as described [here](../middleware/uorb.md#adding-a-new-topic).
To bridge them to ROS 2, see [uXRCE-DDS: Out-of-Tree Messages](../middleware/uxrce_dds.md#out-of-tree-messages).

:::warning
Визначення повідомлень поза деревом uORB не можуть мати ті ж самі назви, що й будь-які звичайні повідомлення uORB.
:::

## Out-of-Tree MAVLink Message Handlers and Streams

An external module can add MAVLink message handlers and streams to the [mavlink module](../modules/modules_communication.md#mavlink) without changing its sources, by calling `px4_add_mavlink_extension()` from its `CMakeLists.txt`:

```cmake
px4_add_mavlink_extension(
	HANDLER_HEADER ${CMAKE_CURRENT_SOURCE_DIR}/MyHandler.hpp
	HANDLERS MyHandler
	STREAM_HEADER ${CMAKE_CURRENT_SOURCE_DIR}/MY_MESSAGE.hpp
	STREAMS MavlinkStreamMyMessage
	SRCS ${CMAKE_CURRENT_SOURCE_DIR}/MyHandler.cpp
	)
```

- Each handler class gets one instance per MAVLink instance, constructed from that instance's `Mavlink &`.
  Its `void handle_message(const mavlink_message_t *msg)` receives every message the instance receives, after the mavlink module's own handlers.
  `HANDLER_HEADER` is included where `Mavlink` is only declared, so define the handler's methods in `SRCS`, which can include `mavlink_main.h`.
- Each stream class is written like the streams in [src/modules/mavlink/streams](https://github.com/PX4/PX4-Autopilot/tree/main/src/modules/mavlink/streams), and joins the list of streams after the module's own.
  The `mavlink stream` command and `MAV_CMD_SET_MESSAGE_INTERVAL` reach it by name or message ID; give it a name and message ID no in-tree stream uses.
- The messages must be in the dialect PX4 is built with (`CONFIG_MAVLINK_DIALECT`).
- `SRCS` are compiled as part of the mavlink module, with their own directory and the directories of the two headers on its include path (`INCLUDES` adds others).
  On NuttX the module is built as a single file (a unity build), so file-static and anonymous-namespace names in `SRCS`, and header names, must not collide with the module's own or another extension's.

The mavlink module reads the registrations when it is configured, which is after every external module.
`src/modules/mavlink/extension_example` is a complete example, built with `CONFIG_MAVLINK_EXTENSION_EXAMPLE`.

## Побудова зовнішніх модулів та повідомлень uORB

Виконайте `make px4_sitl EXTERNAL_MODULES_LOCATION=<path>`.

Будь-яку іншу ціль збірки можна використовувати, але каталог для збирання не повинен існувати.
Якщо вона вже існує, ви також можете просто встановити змінну _cmake_ у папці збірки.

Для наступних поступових збірок `EXTERNAL_MODULES_LOCATION` не потрібно вказувати.
