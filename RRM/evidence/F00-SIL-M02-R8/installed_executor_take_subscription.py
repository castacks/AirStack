# Extracted installed rclpy executor function for offline fake-handle testing only.
# Original source copyright/license: Apache-2.0; see installed-source-provenance.json.
def _take_subscription(self, sub):
        try:
            with sub.handle:
                msg_info = sub.handle.take_message(sub.msg_type, sub.raw)
                if msg_info is None:
                    return None

                if sub._callback_type is Subscription.CallbackType.MessageOnly:
                    msg_tuple = (msg_info[0], )
                else:
                    msg_tuple = msg_info

                async def _execute():
                    await await_or_execute(sub.callback, *msg_tuple)

                return _execute
        except InvalidHandle:
            # Subscription is a Destroyable, which means that on __enter__ it can throw an
            # InvalidHandle exception if the entity has already been destroyed.  Handle that here
            # by just returning an empty argument, which means we will skip doing any real work
            # in _execute_subscription below
            pass

        return None
